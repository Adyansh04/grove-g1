#ifndef G1_ORCHESTRATION__CHECKPOINT_HPP_
#define G1_ORCHESTRATION__CHECKPOINT_HPP_

/**
 * @file checkpoint.hpp
 * @brief Where a mission waits, after a step, for the agent to say whether the step did its work.
 */

#include <behaviortree_cpp/action_node.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include "g1_orchestration/leaf_report.hpp"
#include "g1_orchestration/ros_action_node.hpp"

namespace g1_orchestration
{

/// What the agent found at a checkpoint.
enum class Verdict : std::uint8_t
{
    kHolds,
    kFails,
    kUnknown,
};

/// The agent's answer to a checkpoint.
struct CheckpointAnswer
{
    Verdict     verdict = Verdict::kUnknown;
    std::string reason;  ///< What was found, for the failure's text.
};

/**
 * @class CheckpointDesk
 * @brief The question the mission's checkpoint asks, and the answer to it, across threads: the tree
 *        asks and takes, the service answers.
 */
class CheckpointDesk
{
public:
    /// Asks whether @p step did its work; an answer to an earlier question is dropped.
    void ask(std::string step);

    /// Answers the open question; false when @p step is not the one asked about.
    bool answer(const std::string& step, CheckpointAnswer answer);

    /// The answer to the open question, once, which closes it.
    [[nodiscard]] std::optional<CheckpointAnswer> take();

    /// Closes the question: nobody waits for the answer any more.
    void close();

    /// Whether a question has been asked since the last call: news the agent should not wait for.
    [[nodiscard]] bool askedAnew();

    /// Whether an answer waits to be taken.
    [[nodiscard]] bool answered() const;

private:
    mutable std::mutex              mutex_;
    std::string                     step_;  // Asked about; empty while no question is open.
    std::optional<CheckpointAnswer> answer_;
    bool                            asked_anew_ = false;
};

/**
 * @brief Waits for the agent's verdict on `step`: succeeds when what the step should have left
 * holds, or nobody can tell, and fails with the agent's reason when it does not. Without an answer
 *        within `wait_s` nobody could tell.
 */
class Checkpoint : public BT::StatefulActionNode, public LeafReport
{
public:
    Checkpoint(const std::string& name, const BT::NodeConfig& config, const RosContext& context);
    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void           onHalted() override;

private:
    using Clock = std::chrono::steady_clock;

    CheckpointDesk*          desk_;
    const std::atomic<bool>* stop_;
    double                   wait_s_;
    Clock::time_point        until_{};
};

}  // namespace g1_orchestration

#endif  // G1_ORCHESTRATION__CHECKPOINT_HPP_
