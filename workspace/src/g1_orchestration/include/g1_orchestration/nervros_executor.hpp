#ifndef G1_ORCHESTRATION__NERVROS_EXECUTOR_HPP_
#define G1_ORCHESTRATION__NERVROS_EXECUTOR_HPP_

/**
 * @file nervros_executor.hpp
 * @brief Runs the behavior trees a NervROS agent sends, one mission at a time.
 *
 * The agent compiles a plan to a tree of catalog skills. This node checks it (mission_validator),
 * loads it against the library macros with a factory of its own, takes the arms once for the whole
 * mission, ticks it while reporting what changes, and releases the arms afterwards only when both
 * hands are empty, since a released Dex3 hand goes limp and drops what it holds. A hand is not
 * known to be empty when the arms were already taken before this executor found them, or when a
 * pick was cut off after its goal went out; the arms are then kept, and the hand is treated as
 * holding something, until a place with that arm succeeds.
 *
 * Threads: the action server, the services and the state publisher run on a multi-threaded
 * executor, so StopAll and ValidateMission answer while a mission runs. The mission runs on a
 * thread of its own, and that thread also spins the node the leaves use, between ticks, so leaf
 * callbacks and tree destruction never overlap. A tick can still take long, in a blocking call,
 * so a stop, a cancel or the watchdog also sets a flag the leaves look at before they start
 * anything (RosContext::stop).
 *
 * A pause halts the running step and holds every leaf that would start something (PauseGate),
 * so the base stops and the arms hold where they are; a hand keeps its grip. A step that handles
 * an object is let finish first. Resuming runs the halted step again from its start.
 */

#include <behaviortree_cpp/bt_factory.h>

#include <atomic>
#include <canopy_msgs/srv/report_handling.hpp>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <format>
#include <memory>
#include <mutex>
#include <nervros_interfaces/action/execute_mission.hpp>
#include <nervros_interfaces/msg/heartbeat.hpp>
#include <nervros_interfaces/msg/robot_state.hpp>
#include <nervros_interfaces/srv/checkpoint.hpp>
#include <nervros_interfaces/srv/define_skill.hpp>
#include <nervros_interfaces/srv/forget_skill.hpp>
#include <nervros_interfaces/srv/get_catalog.hpp>
#include <nervros_interfaces/srv/lend_resources.hpp>
#include <nervros_interfaces/srv/pause_mission.hpp>
#include <nervros_interfaces/srv/preview_mission.hpp>
#include <nervros_interfaces/srv/stop_all.hpp>
#include <nervros_interfaces/srv/teleop.hpp>
#include <nervros_interfaces/srv/validate_mission.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "g1_orchestration/authority_port.hpp"
#include "g1_orchestration/checkpoint.hpp"
#include "g1_orchestration/mission_observer.hpp"
#include "g1_orchestration/mission_preview.hpp"
#include "g1_orchestration/mission_validator.hpp"
#include "g1_orchestration/repertoire.hpp"
#include "g1_orchestration/robot_health.hpp"
#include "g1_orchestration/ros_action_node.hpp"
#include "g1_orchestration/server_fleet.hpp"
#include "g1_orchestration/teleop_driver.hpp"

namespace g1_orchestration
{

class MissionExecutor : public rclcpp::Node
{
public:
    using ExecuteMission = nervros_interfaces::action::ExecuteMission;
    using GoalHandle     = rclcpp_action::ServerGoalHandle<ExecuteMission>;
    using RobotState     = nervros_interfaces::msg::RobotState;

    /**
     * @param authority How the arms are taken and released, or null for controller_manager.
     * @param options Node options; tests use them to override parameters.
     * @throws std::exception If a parameter is unusable or the catalog or macros cannot be read.
     */
    explicit MissionExecutor(
        std::shared_ptr<AuthorityPort> authority = nullptr,
        const rclcpp::NodeOptions&     options   = rclcpp::NodeOptions());

    ~MissionExecutor() override;

    MissionExecutor(const MissionExecutor&)            = delete;
    MissionExecutor& operator=(const MissionExecutor&) = delete;
    MissionExecutor(MissionExecutor&&)                 = delete;
    MissionExecutor& operator=(MissionExecutor&&)      = delete;

    /**
     * @brief Ends the mission if one runs, then releases the arms unless a hand holds something.
     *
     * Call it once, while the executor is still spinning, before shutting ROS down.
     */
    void shutdown();

    /**
     * @brief How long a mission may run before the watchdog ends it.
     *
     * @param requested_s What the goal asked for; not positive, or not finite, means no limit.
     * @param worst_case_s The mission's worst case, in seconds.
     * @param factor The margin over the worst case when no limit was asked for.
     * @param cap_s The most any mission may run.
     * @return @p requested_s, else the worst case times @p factor, and never more than @p cap_s.
     */
    [[nodiscard]] static double
    watchdogLimitS(double requested_s, double worst_case_s, double factor, double cap_s);

private:
    /// A hand's load: the id the mission named it by, the id the detector reports it under (the
    /// slug of that, which Place looks for after letting go), and the words it found it by. Or
    /// `unknown`: it may hold something the executor does not know about.
    struct Held
    {
        std::string id;
        std::string seen_as;
        std::string phrase;
        bool        unknown = false;
        /// A place on this hand failed after its goal went out, and may have opened it: the next
        /// reading of the fingers settles what it holds.
        bool after_failed_place = false;
    };

    struct Hands
    {
        Held left;
        Held right;
    };

    /// What one mission ended with, before it is shaped into a result.
    struct Outcome
    {
        std::uint8_t code = ExecuteMission::Result::OUTCOME_SUCCESS;
        std::string  failed_node;
        std::string  failed_step;
        std::string  reason;
        std::string  failure_code;  ///< The stack's own, such as "nav2:208".
        std::string  diagnostics = "[]";
        /// What the steps handed on, as a JSON object by key.
        std::string outputs = "{}";
        /// Set when the robot or the executor ended the mission, not the plan.
        std::uint8_t cause = ExecuteMission::Result::CAUSE_NONE;
    };

    /// Why the tick loop stopped.
    enum class Ended
    {
        kDone,
        kCanceled,
        kStopped,
        kTimeout,
        kShutdown,
        kPausedTooLong,
    };

    /// Where a pause stands, on the mission thread.
    struct Pausing
    {
        /// When the running step was halted, once it has been.
        std::optional<std::chrono::steady_clock::time_point> since;
        /// The pick or place the pause waits for, while it runs.
        std::string finishing;
        /// How long the halted step had run: it does that again, so the watchdog gives it back.
        std::chrono::steady_clock::duration redone{};
    };

    static rclcpp_action::GoalResponse handleGoal(
        const rclcpp_action::GoalUUID&                     uuid,
        const std::shared_ptr<const ExecuteMission::Goal>& goal);
    rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle>& handle);
    /// Starts the mission, or turns the goal away. Nothing escapes it: a callback that threw would
    /// take the executor's thread, and the process, with it.
    void handleAccepted(const std::shared_ptr<GoalHandle>& handle);
    void startMission(const std::shared_ptr<GoalHandle>& handle);
    void rejectGoal(
        const std::shared_ptr<GoalHandle>& handle, const Diagnostic& diagnostic,
        const std::string& reason);
    void onValidate(
        const std::shared_ptr<nervros_interfaces::srv::ValidateMission::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::ValidateMission::Response>& response);
    void onCatalog(
        const std::shared_ptr<nervros_interfaces::srv::GetCatalog::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::GetCatalog::Response>& response);
    void onStopAll(
        const std::shared_ptr<nervros_interfaces::srv::StopAll::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::StopAll::Response>& response);
    void onPreview(
        const std::shared_ptr<nervros_interfaces::srv::PreviewMission::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::PreviewMission::Response>& response);
    void onTeleop(
        const std::shared_ptr<nervros_interfaces::srv::Teleop::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::Teleop::Response>& response);
    void onCheckpoint(
        const std::shared_ptr<nervros_interfaces::srv::Checkpoint::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::Checkpoint::Response>& response);
    void onPause(
        const std::shared_ptr<nervros_interfaces::srv::PauseMission::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::PauseMission::Response>& response);
    void onDefineSkill(
        const std::shared_ptr<nervros_interfaces::srv::DefineSkill::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::DefineSkill::Response>& response);
    void onForgetSkill(
        const std::shared_ptr<nervros_interfaces::srv::ForgetSkill::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::ForgetSkill::Response>& response);
    void onLend(
        const std::shared_ptr<nervros_interfaces::srv::LendResources::Request>&  request,
        const std::shared_ptr<nervros_interfaces::srv::LendResources::Response>& response);
    /// Ends the lend, if there is one, and lets go of the arms as a mission's end does unless a
    /// hand may hold something. Returns whether anything was lent. The letting go runs on a
    /// thread of its own, since its controller calls can take seconds; missions and lends wait
    /// for it.
    bool takeBack(const std::string& why);
    /// Takes back a lend whose client has gone quiet or whose time has run out.
    void checkLend();
    /// Waits until the arms a lend gave back are let go of; the caller holds @p lock on
    /// stop_mutex_.
    void awaitRelease(std::unique_lock<std::mutex>& lock);
    /// Lets go of the arms unless a hand holds something, or may: one the executor knows of, or
    /// one whose fingers stand closed. A hand a failed place left in doubt holds nothing once its
    /// fingers read open. Returns whether the arms are still held.
    bool letGoOfArms();
    /// Tells the world model, if there is one, that the hands of @p arms ("left", "right") no
    /// longer hold what they were reported to have picked, and nobody knows where it went.
    void reportLost(const std::vector<std::string>& arms);
    /// StopAll's work, for the service and for the deadman: halt, cancel, wait, hold. @p cause
    /// goes into the stopped mission's result.
    nervros_interfaces::srv::StopAll::Response
    stopEverything(const std::string& reason, std::uint8_t cause);
    /// Stops the running mission once its agent has been silent past its heartbeat timeout, or
    /// a walking one once the robot can no longer walk.
    void deadman();
    /// The reason the robot cannot walk, once that has lasted health_trip_s_; nullopt otherwise.
    std::optional<std::string> walkTrip(std::chrono::steady_clock::rep now);
    /// The reason the robot cannot stand, once that has lasted health_trip_s_; nullopt otherwise.
    std::optional<std::string> standTrip(std::chrono::steady_clock::rep now);
    /// Why the robot cannot run a mission that needs @p resources now, if it cannot.
    [[nodiscard]] std::optional<std::string>
    healthRefusal(const std::set<std::string>& resources) const;

    void    run(const std::shared_ptr<GoalHandle>& handle);
    Outcome execute(const ExecuteMission::Goal& goal, const std::shared_ptr<GoalHandle>& handle);
    static Outcome rejected(const std::vector<Diagnostic>& diagnostics);

    /// A factory with the real leaves, or with stand-ins that only wait, and the macros
    /// @p validation names, from the skill set @p skills.
    BT::BehaviorTreeFactory
    makeFactory(const SkillSet& skills, bool dry_run, const Validation& validation);
    /// A blackboard holding what each hand holds, as "id=phrase" or empty, for the macros to read.
    BT::Blackboard::Ptr seededBlackboard();
    /// Loads @p xml into @p tree, its number arguments written as decimals, or says why not.
    static std::optional<Diagnostic> load(
        const SkillSet& skills, BT::BehaviorTreeFactory& factory, const std::string& xml,
        const BT::Blackboard::Ptr& blackboard, BT::Tree& tree);

    bool  takeAuthority(const SkillSet& skills, const Validation& validation, Outcome& outcome);
    Ended tickLoop(
        BT::Tree& tree, MissionObserver& observer, const std::shared_ptr<GoalHandle>& handle,
        double limit_s, std::chrono::steady_clock::time_point begin, BT::NodeStatus& status);
    /// Why the mission has to end now, if it does: shutdown, a stop, a cancel or the watchdog.
    [[nodiscard]] std::optional<Ended> interruption(
        const std::shared_ptr<GoalHandle>&    handle,
        std::chrono::steady_clock::time_point deadline) const;
    /**
     * @brief Follows the operator's last pause or resume: holds the leaves, lets a pick or a place
     *        end, halts the running step, or lets the mission go on.
     *
     * @param deadline The watchdog's, moved on by the time a pause took.
     * @return Whether to tick the tree.
     */
    bool followPause(
        BT::Tree& tree, const MissionObserver& observer, Pausing& pausing,
        std::chrono::steady_clock::time_point& deadline);
    /// Raises the stop flag once the running mission is past its limit, even inside a long tick.
    void watchdog();
    void sendFeedback(
        const std::shared_ptr<GoalHandle>& handle, MissionObserver& observer,
        std::chrono::steady_clock::time_point begin, bool paused);
    /// Halts the tree and spins until its cancels have gone out and the servers are quiet.
    std::string halt(BT::Tree& tree);
    /// After a halt: asks again for the goals still in flight and holds the arm, then waits for
    /// the servers to go quiet; those that did not. Nothing after a dry run, which sent no goals.
    std::vector<std::string> sweepAfterHalt();
    /// What StopAll tells the caller, from what actually happened.
    [[nodiscard]] std::string describeStop(
        bool mission, bool halted, std::size_t leaf_servers_asked, std::size_t arm_asked,
        const std::vector<std::string>& busy) const;
    void spinLeaves(std::chrono::duration<double> span);
    void finish(bool execute_mode);

    void noteLeafSuccess(const BT::TreeNode& node);
    /// A pick that was halted while it ran may have got as far as the grasp, and nothing will say.
    void noteLeafHalted(const BT::TreeNode& node);
    /// A place that failed may have opened its hand first: see Held::after_failed_place.
    void noteLeafFailed(const BT::TreeNode& node);
    void pushState();
    /// "; right hand keeps O17", or empty when both hands are; the caller holds live_mutex_.
    [[nodiscard]] std::string describeHandsLocked(const char* verb) const;
    /// What the mission reasons with: the real hands, or a copy of them for a dry run. The caller
    /// holds live_mutex_.
    Hands& handsInUseLocked() { return dry_running_ ? dry_hands_ : hands_; }
    /// Copies what the hands hold into the running mission's blackboard; the caller holds
    /// live_mutex_.
    void syncBlackboardLocked();
    /// Whether a hand holds something, or may; the caller holds live_mutex_.
    [[nodiscard]] bool mayHoldSomethingLocked() const;
    static std::string entryOf(const Held& held);

    double                 tick_rate_hz_;
    double                 max_duration_cap_s_;
    int                    groot2_port_;
    bool                   hands_empty_on_attach_;
    double                 duration_factor_;
    double                 dry_run_time_scale_;
    double                 dry_run_min_leaf_s_;
    double                 feedback_period_s_;
    double                 cancel_settle_s_;
    double                 stop_wait_s_;
    double                 server_discovery_s_;
    double                 max_pause_s_;
    double                 checkpoint_wait_s_;
    MissionObserver::Level event_level_;

    /// The library's skills and the learned ones; each mission keeps the set it started with.
    std::unique_ptr<Repertoire> repertoire_;
    /// The set the running mission was checked against, read by the mission thread alone.
    std::shared_ptr<const SkillSet> mission_skills_;
    std::shared_ptr<AuthorityPort>  authority_;

    rclcpp::CallbackGroup::SharedPtr action_group_;
    rclcpp::CallbackGroup::SharedPtr stop_group_;
    rclcpp::CallbackGroup::SharedPtr query_group_;
    rclcpp::CallbackGroup::SharedPtr state_group_;
    /// The servers' clients and status subscriptions: mutually exclusive, so that status messages
    /// are handled in order and the newest is the one that stays.
    rclcpp::CallbackGroup::SharedPtr status_group_;

    /// The node the leaves use, spun by the mission thread and by nothing else.
    rclcpp::Node::SharedPtr                                     skills_node_;
    rclcpp::Client<canopy_msgs::srv::ReportHandling>::SharedPtr handling_;
    rclcpp::executors::SingleThreadedExecutor                   skills_executor_;

    std::unique_ptr<ServerFleet> leaf_servers_;
    std::unique_ptr<ServerFleet> arm_controller_;

    rclcpp_action::Server<ExecuteMission>::SharedPtr                     action_server_;
    rclcpp::Service<nervros_interfaces::srv::ValidateMission>::SharedPtr validate_service_;
    rclcpp::Service<nervros_interfaces::srv::GetCatalog>::SharedPtr      catalog_service_;
    rclcpp::Service<nervros_interfaces::srv::StopAll>::SharedPtr         stop_service_;
    rclcpp::Service<nervros_interfaces::srv::PreviewMission>::SharedPtr  preview_service_;
    rclcpp::Service<nervros_interfaces::srv::Teleop>::SharedPtr          teleop_service_;
    rclcpp::Service<nervros_interfaces::srv::PauseMission>::SharedPtr    pause_service_;
    rclcpp::Service<nervros_interfaces::srv::Checkpoint>::SharedPtr      checkpoint_service_;
    rclcpp::Service<nervros_interfaces::srv::DefineSkill>::SharedPtr     define_skill_service_;
    rclcpp::Service<nervros_interfaces::srv::ForgetSkill>::SharedPtr     forget_skill_service_;
    rclcpp::Service<nervros_interfaces::srv::LendResources>::SharedPtr   lend_service_;
    /// Its own group: taking the arms takes seconds, and neither a stop nor a query waits on it.
    rclcpp::CallbackGroup::SharedPtr                                    lend_group_;
    rclcpp::Publisher<RobotState>::SharedPtr                            state_pub_;
    rclcpp::TimerBase::SharedPtr                                        state_timer_;
    rclcpp::Subscription<nervros_interfaces::msg::Heartbeat>::SharedPtr heartbeat_sub_;
    rclcpp::TimerBase::SharedPtr                                        deadman_timer_;
    /// Planner and world-model calls for a preview, answered while the preview service waits.
    rclcpp::CallbackGroup::SharedPtr preview_group_;
    rclcpp::CallbackGroup::SharedPtr preview_clients_group_;
    bool                             health_gate_ = true;
    std::unique_ptr<RobotHealth>     health_;
    std::unique_ptr<MissionPreview>  preview_;
    std::unique_ptr<TeleopDriver>    teleop_;
    /// RobotState's boot_id: when this executor started, in nanoseconds since the epoch.
    const std::string boot_id_ =
        std::format("{:x}", std::chrono::system_clock::now().time_since_epoch().count());

    /// Guards the live state below, read by the mission thread, StopAll and the state publisher.
    std::mutex  live_mutex_;
    std::string mission_id_;
    std::string mission_step_;
    bool        base_held_ = false;
    bool        arms_held_ = false;
    bool        stopped_   = false;
    std::string note_;
    Hands       hands_;
    /// What a dry run's what-if hands hold, so that it can walk a pick into a place without
    /// touching what the robot's hands really hold.
    Hands dry_hands_;
    bool  dry_running_ = false;
    /// The running mission's root blackboard, kept in step with what the hands hold.
    BT::Blackboard::Ptr mission_blackboard_;
    /// The keys its steps hand outputs on under; empty in a dry run, which hands nothing on.
    std::set<std::string> mission_outputs_;

    // A mission starts and ends, and a stop lands, under stop_mutex_: a stop is then always
    // for the mission that was running when it was asked for, and cannot end the next one.
    std::mutex        stop_mutex_;
    std::atomic<bool> running_{ false };
    /// The client the arms are lent to, empty when they are not: claimed under this mutex like a
    /// mission, so a lend and a mission exclude each other.
    std::string lent_to_;
    /// Whether the lend includes the base: a walk NervROS runs itself, which a fall then ends.
    std::atomic<bool> lent_base_{ false };
    /// True while the arms a lend gave back are being let go of; released_cv_ says when it ends.
    bool releasing_ = false;
    /// A lend is taking the arms: no mission or other lend may take or release them meanwhile.
    bool                    lend_acquiring_ = false;
    std::condition_variable released_cv_;
    /// When the lend runs out, in steady-clock ticks; 0 when nothing is lent.
    std::atomic<std::chrono::steady_clock::rep> lent_until_{ 0 };
    double                                      max_lend_s_               = 120.0;
    double                                      lend_heartbeat_timeout_s_ = 2.0;
    std::atomic<bool>                           stop_requested_{ false };
    std::string                                 stop_reason_;
    std::uint8_t                                stop_cause_ = ExecuteMission::Result::CAUSE_NONE;
    rclcpp_action::GoalUUID                     goal_id_{};
    /// Set by a stop, a cancel, the watchdog or a shutdown: what the leaves look at.
    std::atomic<bool> halting_{ false };
    /// The operator's last word: true to pause the running mission, false to go on with it.
    std::atomic<bool> pause_wanted_{ false };
    /// True from a pause until the resume, also while a pick or place it waits for ends.
    std::atomic<bool> paused_{ false };
    /// Closed while paused: a leaf about to start something waits instead.
    PauseGate pause_gate_;
    /// Where the mission's checkpoints ask, and the agent's answers land.
    CheckpointDesk checkpoints_;
    /// When the watchdog fires, in steady-clock ticks; 0 when no mission runs.
    std::atomic<std::chrono::steady_clock::rep> deadline_ticks_{ 0 };
    /// The running mission's heartbeat timeout in steady-clock ticks; 0 for none.
    std::atomic<std::chrono::steady_clock::rep> heartbeat_timeout_ticks_{ 0 };
    /// When the last heartbeat came, in steady-clock ticks.
    std::atomic<std::chrono::steady_clock::rep> heartbeat_ticks_{ 0 };
    /// Set once the deadman has stopped the running mission, so it stops it once.
    std::atomic<bool> deadman_fired_{ false };
    /// The client whose heartbeats count for the running mission; empty counts any.
    std::mutex  heartbeat_mutex_;
    std::string heartbeat_client_;
    double      max_heartbeat_timeout_s_ = 10.0;
    /// Whether the running mission walks, so the deadman also watches that the robot still can.
    std::atomic<bool> mission_walks_{ false };
    /// Since when the robot has been unable to walk during it, in steady-clock ticks; 0 if able.
    std::atomic<std::chrono::steady_clock::rep> unhealthy_since_{ 0 };
    /// Since when the robot has been unable to stand during a lend, in steady-clock ticks; 0 if able.
    std::atomic<std::chrono::steady_clock::rep> unsteady_since_{ 0 };
    double                                      health_trip_s_ = 0.5;
    /// Whether kept skills are written to disk (learned_skills_dir is set).
    bool                    skills_persist_ = false;
    std::atomic<bool>       shutting_down_{ false };
    std::mutex              halted_mutex_;
    std::condition_variable halted_cv_;
    bool                    halted_ = true;

    /// Guards worker_, which the action callback and shutdown() both touch.
    std::mutex worker_mutex_;
    /// Last, so they join before anything they use is destroyed. releaser_ lets go of the arms
    /// after a lend; a new one is started only after the last has finished.
    std::jthread worker_;
    /// Guards releaser_, which takeBack() starts from several threads and shutdown() joins.
    std::mutex   releaser_mutex_;
    std::jthread releaser_;
};

}  // namespace g1_orchestration

#endif  // G1_ORCHESTRATION__NERVROS_EXECUTOR_HPP_
