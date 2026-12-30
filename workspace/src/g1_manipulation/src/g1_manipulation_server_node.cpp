/**
 * @file g1_manipulation_server_node.cpp
 * @brief The pick, place and posture action servers, planned and executed through MoveIt.
 */

#include "g1_manipulation/g1_manipulation_server_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <limits>
#include <memory>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <numbers>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "g1_manipulation/grasp_filter.hpp"

namespace g1_manipulation
{

namespace
{

// A Cartesian fraction at or above this is a line walked to its end.
constexpr double kLineComplete = 0.99;

// Base travel during a place's reach below this is not worth a log line.
constexpr double kReportShiftM = 0.01;

rclcpp::QoS objectsQos()
{
    return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
}

}  // namespace

bool resolveArm(const std::string& arm, ArmContext& out)
{
    if (arm != "left" && arm != "right")
    {
        return false;
    }
    out.arm_group   = arm + "_arm";
    out.hand_group  = arm + "_hand";
    out.palm_link   = arm + "_hand_palm_link";
    out.grasp_frame = arm + "_hand_grasp_frame";
    out.is_left     = arm == "left";
    return true;
}

G1ManipulationServer::G1ManipulationServer(const rclcpp::NodeOptions& options)
  : rclcpp::Node("g1_manipulation_server", options)
  , tf_buffer_(get_clock())
  , tf_listener_(tf_buffer_)
{
    declareParameters();

    objects_sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
        "/objects",
        objectsQos(),
        [this](const vision_msgs::msg::Detection3DArray::ConstSharedPtr& msg) { onObjects(msg); });

    joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states",
        rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::JointState::ConstSharedPtr& msg) {
            const std::lock_guard<std::mutex> lock(joint_states_mutex_);
            joint_states_ = *msg;
        });

    grasps_ =
        create_client<g1_msgs::srv::GenerateGrasps>(get_parameter("grasp_service").as_string());
    if (get_parameter("publish_markers").as_bool())
    {
        // Transient local: published once per pick, and RViz may connect after that.
        grasp_plan_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "~/grasp_plan",
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    }
    get_scene_     = create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    apply_scene_   = create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
    check_state_   = create_client<moveit_msgs::srv::GetStateValidity>("/check_state_validity");
    clear_octomap_ = create_client<std_srvs::srv::Empty>("/clear_octomap");
}

G1ManipulationServer::~G1ManipulationServer()
{
    while (goals_running_.load() > 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

void G1ManipulationServer::declareParameters()
{
    live_doubles_ = {
        { "approach_height_m", &approach_height_m_ },
        { "place_approach_height_m", &place_approach_height_m_ },
        { "place_reach_m", &place_reach_m_ },
        { "place_side_m", &place_side_m_ },
        { "place_edge_margin_m", &place_edge_margin_m_ },
        { "place_container_max_m", &place_container_max_m_ },
        { "grasp_depth_below_top_m", &grasp_depth_below_top_m_ },
        { "grasp_surface_clearance_m", &grasp_surface_clearance_m_ },
        { "grasp_closing_clearance_m", &grasp_closing_clearance_m_ },
        { "grasp_max_backoff_m", &grasp_max_backoff_m_ },
        { "pick_support_half_width_m", &pick_support_half_width_m_ },
        { "pick_support_thickness_m", &pick_support_thickness_m_ },
        { "pick_support_margin_m", &pick_support_margin_m_ },
        { "place_finger_clearance_m", &place_finger_clearance_m_ },
        { "arm_clear_height_m", &arm_clear_height_m_ },
        { "min_grip_height_m", &min_grip_height_m_ },
        { "settle_tolerance_m", &settle_tolerance_m_ },
        { "max_grasp_offset_m", &max_grasp_offset_m_ },
        { "max_grasp_width_m", &max_grasp_width_m_ },
        { "min_approach_forward", &min_approach_forward_ },
        { "max_grip_offset_m", &max_grip_offset_m_ },
        { "scene_object_padding_m", &scene_object_padding_m_ },
        { "max_place_offset_m", &max_place_offset_m_ },
        { "grasp_refresh_max_shift_m", &grasp_refresh_max_shift_m_ },
        { "reaim_clearance_m", &reaim_clearance_m_ },
        { "settle_wait_s", &settle_wait_s_ },
        { "lift_height_m", &lift_height_m_ },
        { "hand_close_s", &hand_close_s_ },
        { "hand_span_open_m", &hand_span_open_m_ },
        { "hand_span_closed_m", &hand_span_closed_m_ },
        { "grip_preload_m", &grip_preload_m_ },
        { "grip_start_margin_m", &grip_start_margin_m_ },
        { "grip_max_width_m", &grip_max_width_m_ },
        { "grip_search_step_m", &grip_search_step_m_ },
        { "grip_search_beyond_m", &grip_search_beyond_m_ },
        { "grip_settled_speed_rad_s", &grip_settled_speed_rad_s_ },
        { "grip_hold_bias_rad", &grip_hold_bias_rad_ },
        { "grip_min_position_error_rad", &grip_min_position_error_rad_ },
        { "grip_min_effort_nm", &grip_min_effort_nm_ },
        { "grip_min_error_share", &grip_min_error_share_ },
        { "place_tolerance_m", &place_tolerance_m_ },
        { "place_footprint_margin_m", &place_footprint_margin_m_ },
        { "place_confirm_timeout_s", &place_confirm_timeout_s_ },
        { "sighting_memory_s", &sighting_memory_s_ },
        { "octomap_rebuild_wait_s", &octomap_rebuild_wait_s_ },
        { "planning_time_s", &planning_time_s_ },
        { "grasp_timeout_s", &grasp_timeout_s_ },
        { "min_grasp_score", &min_grasp_score_ },
        { "approach_standoff_m", &approach_standoff_m_ },
        { "ik_timeout_s", &ik_timeout_s_ },
        { "cartesian_step_m", &cartesian_step_m_ },
        { "move_hand_max_reach_m", &move_hand_max_reach_m_ },
        { "move_hand_point_reach_m", &move_hand_point_reach_m_ },
        { "move_hand_speed", &move_hand_speed_ },
        { "move_hand_max_s", &move_hand_max_s_ },
    };
    live_ints_ = {
        { "settle_attempts", &settle_attempts_ },
        { "lift_attempts", &lift_attempts_ },
        { "planning_attempts", &planning_attempts_ },
        { "max_grasp_candidates", &max_grasp_candidates_ },
        { "grasp_tries", &grasp_tries_ },
        { "grasp_rounds", &grasp_rounds_ },
        { "move_hand_orientations", &move_hand_orientations_ },
    };
    for (const auto& [name, value] : live_doubles_)
    {
        *value = declare_parameter<double>(name, *value);
    }
    for (const auto& [name, value] : live_ints_)
    {
        *value = static_cast<int>(declare_parameter<int>(name, *value));
    }
    grip_check_enabled_ = declare_parameter<bool>("grip_check_enabled", grip_check_enabled_);
    object_timeout_s_   = declare_parameter<double>("object_timeout_ms", 1000.0) / 1000.0;
    max_approach_tilt_rad_ =
        declare_parameter<double>("max_approach_tilt_deg", 90.0) * M_PI / 180.0;

    // Read once, by the constructor or initialize().
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only   = true;
    velocity_scaling_ = declare_parameter<double>("velocity_scaling", velocity_scaling_, fixed);
    grasp_rpy_ = declare_parameter<std::vector<double>>("grasp_rpy", { -M_PI_2, 0.0, 0.0 }, fixed);
    grasp_source_         = declare_parameter<std::string>("grasp_source", "fixed_top_down", fixed);
    generated_grasp_arms_ = declare_parameter<std::vector<std::string>>(
        "generated_grasp_arms",
        generated_grasp_arms_,
        fixed);
    move_hand_left_shoulder_ =
        declare_parameter<std::string>("move_hand_left_shoulder", move_hand_left_shoulder_, fixed);
    move_hand_right_shoulder_ =
        declare_parameter<std::string>("move_hand_right_shoulder", move_hand_right_shoulder_, fixed);
    move_hand_point_side_steps_m_ = declare_parameter<std::vector<double>>(
        "move_hand_point_side_steps_m",
        move_hand_point_side_steps_m_,
        fixed);
    pick_support_reach_m_ =
        declare_parameter<std::vector<double>>("pick_support_reach_m", pick_support_reach_m_, fixed);
    if (pick_support_reach_m_.size() != 2 || pick_support_reach_m_[0] < 0.0 ||
        pick_support_reach_m_[1] < 0.0)
    {
        throw std::invalid_argument(
            "pick_support_reach_m needs 2 lengths, toward the robot then away, not negative");
    }
    declare_parameter<std::string>("grasp_service", "/g1_grasp_engine/generate_grasps", fixed);
    world_frame_ = declare_parameter<std::string>("world_frame", world_frame_, fixed);
    declare_parameter<bool>("publish_markers", false, fixed);
    const std::vector<double> offset = declare_parameter<std::vector<double>>(
        "graspgen_to_grasp_frame_xyz_rpy",
        std::vector<double>(graspgen_offset_.begin(), graspgen_offset_.end()),
        fixed);
    // Refused rather than padded: a short list read as identity rpy is a silently wrong grasp.
    if (offset.size() != graspgen_offset_.size())
    {
        throw std::invalid_argument(
            "graspgen_to_grasp_frame_xyz_rpy needs 6 numbers, xyz then rpy; got " +
            std::to_string(offset.size()));
    }
    std::ranges::copy(offset, graspgen_offset_.begin());
    graspgen_offset_mirrored_ = mirroredGripperOffset(graspgen_offset_);
    if (grasp_rpy_.size() != 3)
    {
        throw std::invalid_argument("grasp_rpy needs exactly 3 entries");
    }

    // Goal threads read the tunables unlocked, so a set is refused while one runs. Goal
    // acceptance shares this callback's group, so busy_ cannot change during the check.
    parameters_ =
        add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& updated) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = !busy_.load();
            if (!result.successful)
            {
                result.reason = "a goal is running; set tunables between goals";
                return result;
            }
            for (const rclcpp::Parameter& parameter : updated)
            {
                const std::string& name = parameter.get_name();
                if (const auto found = live_doubles_.find(name); found != live_doubles_.end())
                {
                    *found->second = parameter.as_double();
                }
                else if (const auto count = live_ints_.find(name); count != live_ints_.end())
                {
                    *count->second = static_cast<int>(parameter.as_int());
                }
                else if (name == "grip_check_enabled")
                {
                    grip_check_enabled_ = parameter.as_bool();
                }
                else if (name == "object_timeout_ms")
                {
                    object_timeout_s_ = parameter.as_double() / 1000.0;
                }
                else if (name == "max_approach_tilt_deg")
                {
                    max_approach_tilt_rad_ = parameter.as_double() * M_PI / 180.0;
                }
            }
            return result;
        });
}

bool G1ManipulationServer::acquire()
{
    bool expected = false;
    if (!busy_.compare_exchange_strong(expected, true))
    {
        RCLCPP_WARN(get_logger(), "rejecting a goal: the arm is already running one");
        return false;
    }
    return true;
}

void G1ManipulationServer::initialize()
{
    // both_arms takes named postures only; pose goals would need the subgroup IK g1.srdf omits.
    for (const char* name : { "left_arm", "right_arm", "both_arms", "left_hand", "right_hand" })
    {
        MoveGroup& group = groups_.try_emplace(name, shared_from_this(), name).first->second;
        group.setMaxVelocityScalingFactor(velocity_scaling_);
        group.setMaxAccelerationScalingFactor(velocity_scaling_);
        group.setPlanningTime(planning_time_s_);
    }
    planning_frame_ = groups_.at("left_arm").getPlanningFrame();

    // Servers only once the groups exist, so an early goal is refused rather than timed out.
    pick_server_ = rclcpp_action::create_server<Pick>(
        this,
        "~/pick",
        [this](const rclcpp_action::GoalUUID&, const std::shared_ptr<const Pick::Goal>&) {
            return acquire() ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
                               rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<GoalHandle<Pick>>&) {
            return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle<Pick>>& handle) {
            std::thread{ [this, handle] {
                runGuarded([&] { executePick(handle); }, handle);
            } }.detach();
        });

    place_server_ = rclcpp_action::create_server<Place>(
        this,
        "~/place",
        [this](const rclcpp_action::GoalUUID&, const std::shared_ptr<const Place::Goal>&) {
            return acquire() ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
                               rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<GoalHandle<Place>>&) {
            return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle<Place>>& handle) {
            std::thread{ [this, handle] {
                runGuarded([&] { executePlace(handle); }, handle);
            } }.detach();
        });

    posture_server_ = rclcpp_action::create_server<SetArmPosture>(
        this,
        "~/set_arm_posture",
        [this](const rclcpp_action::GoalUUID&, const std::shared_ptr<const SetArmPosture::Goal>&) {
            return acquire() ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
                               rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<GoalHandle<SetArmPosture>>&) {
            return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle<SetArmPosture>>& handle) {
            std::thread{ [this, handle] {
                runGuarded([&] { executeSetArmPosture(handle); }, handle);
            } }.detach();
        });

    move_hand_server_ = rclcpp_action::create_server<MoveHand>(
        this,
        "~/move_hand",
        [this](const rclcpp_action::GoalUUID&, const std::shared_ptr<const MoveHand::Goal>&) {
            return acquire() ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
                               rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<GoalHandle<MoveHand>>&) {
            return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle<MoveHand>>& handle) {
            std::thread{ [this, handle] {
                runGuarded([&] { executeMoveHand(handle); }, handle);
            } }.detach();
        });

    RCLCPP_INFO(
        get_logger(),
        "Manipulation skills up, planning in '%s'. Executing needs the arm and hands already "
        "acquired; this node never takes control authority itself.",
        planning_frame_.c_str());
}

G1ManipulationServer::MoveGroup* G1ManipulationServer::groupFor(const std::string& name)
{
    const auto it = groups_.find(name);
    return it == groups_.end() ? nullptr : &it->second;
}

void G1ManipulationServer::executePick(const std::shared_ptr<GoalHandle<Pick>>& goal_handle)
{
    const auto goal     = goal_handle->get_goal();
    auto       result   = std::make_shared<Pick::Result>();
    auto       feedback = std::make_shared<Pick::Feedback>();

    ArmContext arm;
    if (!resolveArm(goal->arm, arm))
    {
        result->success = false;
        result->message = "arm must be 'left' or 'right', got '" + goal->arm + "'";
        goal_handle->abort(result);
        return;
    }
    MoveGroup* arm_group  = groupFor(arm.arm_group);
    MoveGroup* hand_group = groupFor(arm.hand_group);

    // Every exit leaves the hand open, nothing attached and the scene restored, so a retry starts
    // from a defined state.
    bool       descended = false;
    const auto clean_up  = [&] {
        moveHandTo(*hand_group, "pinch_ready");
        // A thumb that rests on the surface would fail the way up at its start.
        removeFromScene(kPickSupportId);
        // Up before the exemptions go, or the arm is left standing in the map.
        if (descended)
        {
            backOff(arm, *arm_group);
        }
        removeFromScene(goal->object_id);
        setHandContact(arm, { "<octomap>", goal->object_id, kPickSupportId }, false);
    };
    const auto fail = [&](const std::string& phase, const std::string& why) {
        clean_up();
        result->success = false;
        result->message = phase + ": " + why;
        goal_handle->abort(result);
    };
    const auto cancelled = [&](const std::string& phase) {
        clean_up();
        result->success = false;
        result->message = phase + ": cancelled";
        goal_handle->canceled(result);
    };
    // Once the hand has closed on the object a cancel keeps it: opening the hand would drop it,
    // and the stop behind the cancel holds the arm where it is, so nothing moves.
    const auto cancelled_holding = [&](const std::string& phase) {
        removeFromScene(kPickSupportId);
        // The object maps itself while held, as after a finished pick.
        setHandContact(arm, { "<octomap>", goal->object_id, kPickSupportId }, false);
        setHandContact(arm, { "<octomap>", goal->object_id }, true, /*include_links=*/false);
        result->success = false;
        result->message =
            phase + ": cancelled; the " + goal->arm + " hand keeps " + goal->object_id;
        goal_handle->canceled(result);
    };

    feedback->phase = Pick::Feedback::PHASE_LOCATING;
    goal_handle->publish_feedback(feedback);
    // A standing object has not moved since its last sighting, which covers detector misses.
    auto detection = lookUpObject(goal->object_id);
    if (!detection)
    {
        detection = lastSighting(goal->object_id);
    }
    if (!detection)
    {
        fail(Pick::Feedback::PHASE_LOCATING, "no fresh pose for '" + goal->object_id + "'");
        return;
    }
    const auto object_pose =
        toPlanningFrame(detection->results.front().pose.pose, detection->header.frame_id);
    if (!object_pose)
    {
        fail(Pick::Feedback::PHASE_LOCATING, "could not transform the object pose");
        return;
    }
    // The Dex3 closes round so much at most: a wider object would be pushed, not held.
    if (const double across = std::min(detection->bbox.size.x, detection->bbox.size.y);
        across > max_grasp_width_m_)
    {
        fail(
            Pick::Feedback::PHASE_LOCATING,
            std::format(
                "'{}' is {:.0f} mm across at its narrowest; the hand closes round {:.0f} mm at "
                "most",
                goal->object_id,
                across * 1000.0,
                max_grasp_width_m_ * 1000.0));
        return;
    }
    moveit_msgs::msg::CollisionObject object = publishCollisionObject(*detection, *object_pose);
    // A hand by or below the table top would sweep its edge on the way to the object: straight up
    // first, so the reach comes down from above.
    if (geometry_msgs::msg::Pose hand = arm_group->getCurrentPose(arm.grasp_frame).pose;
        hand.position.z <
        object_pose->position.z - (0.5 * detection->bbox.size.z) + arm_clear_height_m_)
    {
        hand.position.z =
            object_pose->position.z - (0.5 * detection->bbox.size.z) + arm_clear_height_m_;
        // A hand by the table's edge stands in voxels it casts itself, which fail the line at its
        // start: exempt for this move alone, as a lift away from the table.
        setHandContact(arm, { "<octomap>" }, true);
        // An arm hanging straight down is singular, so the line cannot start there: a planned
        // move takes the hand up instead, round the table.
        const bool raised = moveStraight(*arm_group, hand, arm.grasp_frame, "clear", 0.0) > 0.0 ||
                            moveTo(*arm_group, hand, arm.grasp_frame, "clear");
        setHandContact(arm, { "<octomap>" }, false);
        if (!raised)
        {
            fail(Pick::Feedback::PHASE_LOCATING, "could not raise the hand clear of the table");
            return;
        }
    }
    publishSupport(arm, *object_pose, detection->bbox.size.z, pick_support_margin_m_);
    // pinch_ready, not open: an open thumb hangs low enough to ground on the table first. Opened
    // before the grasps are chosen, whose pregrasps are checked with the hand as it will be.
    if (!moveHandTo(*hand_group, "pinch_ready"))
    {
        fail(Pick::Feedback::PHASE_LOCATING, "the hand would not open to pinch_ready");
        return;
    }
    // The walk leaves voxels where the arm's own links were, and a state inside them fails every
    // check and plan before it is searched: the map is rebuilt from where the arm is now.
    clearOctomap();

    std::string                  why;
    std::vector<ConsideredGrasp> verdicts;
    const auto                   choose = [&] {
        std::vector<GraspPlan> usable;
        // A generator draws other grasps each time it is asked.
        for (int round = 0;
             usable.empty() && round < std::max(grasp_rounds_, 1) && !goal_handle->is_canceling();
             ++round)
        {
            verdicts.clear();
            usable = chooseGrasps(
                *detection,
                *object_pose,
                arm,
                why,
                grasp_plan_pub_ ? &verdicts : nullptr);
        }
        if (grasp_plan_pub_)
        {
            publishGraspPlan(usable.empty() ? nullptr : &usable.front(), verdicts);
        }
        return usable;
    };
    std::vector<GraspPlan> plans = choose();
    if (plans.empty() && !goal_handle->is_canceling())
    {
        fail(Pick::Feedback::PHASE_LOCATING, "no usable grasp: " + why);
        return;
    }

    // Cancels are honoured between phases; a trajectory already executing cannot be unwound here.
    if (goal_handle->is_canceling())
    {
        cancelled(Pick::Feedback::PHASE_PREGRASP);
        return;
    }
    feedback->phase = Pick::Feedback::PHASE_PREGRASP;
    goal_handle->publish_feedback(feedback);
    // A pregrasp that solves can still have no collision-free way to it: the next one may.
    const auto first_reached = [&]() -> const GraspPlan* {
        for (const GraspPlan& plan : plans)
        {
            // A stop cancels the trajectory, which reads as a failed move: the next plan would
            // set the arm moving again after it.
            if (goal_handle->is_canceling())
            {
                return nullptr;
            }
            RCLCPP_INFO(
                get_logger(),
                "picking '%s' with the %s grasp",
                goal->object_id.c_str(),
                plan.origin.c_str());
            if (moveToPregrasp(*arm_group, plan, arm.grasp_frame))
            {
                return &plan;
            }
        }
        return nullptr;
    };
    const GraspPlan* chosen = first_reached();
    if (chosen == nullptr && !goal_handle->is_canceling())
    {
        // Every plan fails at its start when a finger stands in voxels it cast itself: lift the
        // hand straight out of them, exempt for that move alone, and plan again.
        RCLCPP_WARN(
            get_logger(),
            "pregrasp: no way to any pregrasp; lifting the hand clear and retrying");
        setHandContact(arm, { "<octomap>" }, true);
        backOff(arm, *arm_group);
        setHandContact(arm, { "<octomap>" }, false);
        clearOctomap();
        if (std::vector<GraspPlan> others = choose(); !others.empty())
        {
            plans = std::move(others);
        }
        chosen = first_reached();
    }
    if (goal_handle->is_canceling())
    {
        cancelled(Pick::Feedback::PHASE_PREGRASP);
        return;
    }
    if (chosen == nullptr)
    {
        // Where, because the cause is usually where the base stopped.
        const geometry_msgs::msg::Point& at = plans.back().pregrasp.position;
        fail(
            Pick::Feedback::PHASE_PREGRASP,
            std::format(
                "could not reach the pregrasp pose of any of {} grasps, the last at ({:.3f} "
                "{:.3f} {:.3f}) in {}",
                plans.size(),
                at.x,
                at.y,
                at.z,
                planning_frame_));
        return;
    }
    const geometry_msgs::msg::Pose& pregrasp_goal = chosen->pregrasp;
    // The droop comes out up here in clear air, not by dragging the hand sideways at the object.
    if (!settleOnPose(*arm_group, pregrasp_goal, arm.grasp_frame, "pregrasp"))
    {
        fail(Pick::Feedback::PHASE_PREGRASP, "the hand would not settle on the pregrasp pose");
        return;
    }

    if (goal_handle->is_canceling())
    {
        cancelled(Pick::Feedback::PHASE_APPROACH);
        return;
    }
    feedback->phase = Pick::Feedback::PHASE_APPROACH;
    goal_handle->publish_feedback(feedback);

    // Re-measured at the pregrasp: on its legs the robot's pelvis moves while the arm reaches,
    // and the pelvis-frame target moves with it. Only the position follows the object's shift.
    geometry_msgs::msg::Pose descent_goal = chosen->grasp;
    if (const auto fresh = lookUpObject(goal->object_id))
    {
        if (const auto fresh_pose =
                toPlanningFrame(fresh->results.front().pose.pose, fresh->header.frame_id))
        {
            const double dx    = fresh_pose->position.x - object_pose->position.x;
            const double dy    = fresh_pose->position.y - object_pose->position.y;
            const double dz    = fresh_pose->position.z - object_pose->position.z;
            const double shift = std::hypot(dx, dy, dz);
            // Larger than body sway is a different object or a bad frame.
            if (shift > grasp_refresh_max_shift_m_)
            {
                RCLCPP_WARN(
                    get_logger(),
                    "approach: '%s' moved %.0f mm since it was located, past the %.0f mm this "
                    "correction trusts; descending on the original pose",
                    goal->object_id.c_str(),
                    shift * 1000.0,
                    grasp_refresh_max_shift_m_ * 1000.0);
            }
            else
            {
                descent_goal.position.x += dx;
                descent_goal.position.y += dy;
                descent_goal.position.z += dz;
                // The attached body has to sit where the object is now.
                geometry_msgs::msg::Point& at = object.primitive_poses.front().position;
                at.x += dx;
                at.y += dy;
                at.z += dz;
                RCLCPP_INFO(
                    get_logger(),
                    "approach: re-aimed %.0f mm for body sway since the object was located",
                    shift * 1000.0);
            }
        }
    }

    // Staged while the object is still in the scene, so the way there avoids it: along the line,
    // which keeps the posture it was checked in, or planned where the scene blocks that.
    const geometry_msgs::msg::Pose staging = stagingPose(pregrasp_goal, descent_goal);
    if (moveStraight(*arm_group, staging, arm.grasp_frame, "stage", 1.0) < 1.0 &&
        !moveTo(*arm_group, staging, arm.grasp_frame, "stage"))
    {
        RCLCPP_WARN(get_logger(), "approach: could not stage above the object; descending anyway");
    }
    // Then remove-descend-close-attach, as MoveIt's own pick does. Contact is allowed only for
    // the last few centimetres: exempt all skill long, a plan could route through the table.
    removeFromScene(goal->object_id);
    // The grasp stands closer to the table than the margin allows; the descent is a short line.
    publishSupport(arm, *object_pose, detection->bbox.size.z, 0.0);
    clearOctomapKeeping(arm, { "<octomap>" });
    descended = true;
    if (!descendOnto(*arm_group, pregrasp_goal, descent_goal, arm.grasp_frame, max_grasp_offset_m_))
    {
        fail(Pick::Feedback::PHASE_APPROACH, "could not reach the grasp pose");
        return;
    }

    if (goal_handle->is_canceling())
    {
        cancelled(Pick::Feedback::PHASE_GRASP);
        return;
    }
    feedback->phase = Pick::Feedback::PHASE_GRASP;
    goal_handle->publish_feedback(feedback);
    // Both horizontal sides: depth sees only the near surface, so one of them reads short.
    const double widest_m    = std::max(detection->bbox.size.x, detection->bbox.size.y);
    const double narrowest_m = std::min(detection->bbox.size.x, detection->bbox.size.y);
    if (!closeHandOn(*hand_group, arm, widest_m, narrowest_m))
    {
        fail(Pick::Feedback::PHASE_GRASP, "the hand did not close");
        return;
    }
    std::string grip;
    if (!isHolding(arm, grip, /*opposed=*/true))
    {
        fail(Pick::Feedback::PHASE_GRASP, "the hand closed on nothing: " + grip);
        return;
    }

    // Built here rather than attachObject(id, link), which only promotes an object still in the
    // world. The hand, palm and wrist may touch it, as allowHandContact() exempts them.
    moveit_msgs::msg::AttachedCollisionObject attached;
    attached.link_name        = arm.palm_link;
    attached.object           = object;
    attached.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    attached.touch_links =
        hand_group->getRobotModel()->getJointModelGroup(arm.hand_group)->getLinkModelNames();
    attached.touch_links.push_back(arm.palm_link);
    const std::string side = arm.is_left ? "left" : "right";
    for (const char* wrist : { "_wrist_pitch_link", "_wrist_yaw_link", "_wrist_roll_link" })
    {
        attached.touch_links.push_back(side + wrist);
    }
    planning_scene_.applyAttachedCollisionObject(attached);
    // The object still sits in the surface's voxels, and the fingers may rest on the table under
    // it, so the lift starts exempt from both.
    setHandContact(arm, { "<octomap>", goal->object_id, kPickSupportId }, true);

    if (goal_handle->is_canceling())
    {
        cancelled_holding(Pick::Feedback::PHASE_LIFT);
        return;
    }
    feedback->phase = Pick::Feedback::PHASE_LIFT;
    goal_handle->publish_feedback(feedback);
    // Straight up from where the hand closed. A free planner with the table exempt would drag
    // the object across it, so each retry starts a new line from wherever the last one stopped.
    // A stop cancels the arm's trajectory too and cuts a line short, so the cancel is checked
    // before each attempt, not taken for a failed lift.
    geometry_msgs::msg::Pose lifted = descent_goal;
    lifted.position.z += lift_height_m_;
    double lift_fraction = 0.0;
    bool   lifted_some   = false;
    for (int attempt = 0; attempt < lift_attempts_; ++attempt)
    {
        if (goal_handle->is_canceling())
        {
            cancelled_holding(Pick::Feedback::PHASE_LIFT);
            return;
        }
        lift_fraction = moveStraight(*arm_group, lifted, arm.grasp_frame, "lift", 0.0);
        lifted_some   = lifted_some || lift_fraction > 0.0;
        if (lift_fraction <= 0.0 || lift_fraction >= kLineComplete)
        {
            break;
        }
    }
    if (goal_handle->is_canceling())
    {
        cancelled_holding(Pick::Feedback::PHASE_LIFT);
        return;
    }
    if (!lifted_some && !moveTo(*arm_group, lifted, arm.grasp_frame, "lift"))
    {
        if (goal_handle->is_canceling())
        {
            cancelled_holding(Pick::Feedback::PHASE_LIFT);
            return;
        }
        fail(Pick::Feedback::PHASE_LIFT, "could not lift clear of the surface");
        return;
    }
    // The gap to the target is mostly sag under load; only a short line is an obstacle.
    if (const auto residual = residualTo(*arm_group, lifted, arm.grasp_frame, "lift"))
    {
        RCLCPP_INFO(
            get_logger(),
            "lift: walked %.0f%% of the line, ended %.0f mm below the %.0f mm target",
            lift_fraction * 100.0,
            std::abs(residual->z) * 1000.0,
            lift_height_m_ * 1000.0);
    }
    // Reported only: a cradled object loads the fingers too little to tell held from dropped.
    if (std::string after_lift; !isHolding(arm, after_lift))
    {
        RCLCPP_INFO(get_logger(), "lift: %s", after_lift.c_str());
    }
    // Where it is says what the fingers cannot: seen in a frame taken after the lift and not risen
    // with the hand, the hand came up without it. Held, the hand hides it or carries it up.
    const geometry_msgs::msg::Point& stood = detection->results.front().pose.pose.position;
    const std::vector<Detection>     after_lift =
        sightingsAfter(goal->object_id, now(), place_confirm_timeout_s_, [&goal_handle] {
            return goal_handle->is_canceling();
        });
    if (goal_handle->is_canceling())
    {
        cancelled_holding(Pick::Feedback::PHASE_LIFT);
        return;
    }
    for (const Detection& after : after_lift)
    {
        const geometry_msgs::msg::Point& at   = after.results.front().pose.pose.position;
        const double                     rise = at.z - stood.z;
        if (rise < 0.5 * lift_height_m_ &&
            std::hypot(at.x - stood.x, at.y - stood.y) < max_grasp_width_m_)
        {
            fail(
                Pick::Feedback::PHASE_LIFT,
                std::format(
                    "the hand rose without {}: it is seen {:.0f} mm from where it stood",
                    goal->object_id,
                    1000.0 * std::abs(rise)));
            return;
        }
    }

    // The hand goes back to respecting the map, but the object maps itself while held, so it
    // stays exempt from its own voxels until the place.
    removeFromScene(kPickSupportId);
    setHandContact(arm, { "<octomap>", goal->object_id, kPickSupportId }, false);
    setHandContact(arm, { "<octomap>", goal->object_id }, true, /*include_links=*/false);
    result->success = true;
    result->message = "picked " + goal->object_id + " with the " + goal->arm + " hand, " + grip;
    goal_handle->succeed(result);
}

void G1ManipulationServer::executePlace(const std::shared_ptr<GoalHandle<Place>>& goal_handle)
{
    const auto goal     = goal_handle->get_goal();
    auto       result   = std::make_shared<Place::Result>();
    auto       feedback = std::make_shared<Place::Feedback>();
    const auto refuse   = [&](const std::string& why) {
        result->success = false;
        result->message = why;
        goal_handle->abort(result);
    };

    ArmContext arm;
    if (!resolveArm(goal->arm, arm))
    {
        refuse("arm must be 'left' or 'right', got '" + goal->arm + "'");
        return;
    }
    MoveGroup* arm_group  = groupFor(arm.arm_group);
    MoveGroup* hand_group = groupFor(arm.hand_group);

    // What this arm holds, from the planning scene; the attach in executePick put it there.
    std::string                               held_id;
    double                                    held_height = 0.0;
    moveit_msgs::msg::AttachedCollisionObject held;
    const moveit::core::JointModelGroup*      arm_links =
        arm_group->getRobotModel()->getJointModelGroup(arm.arm_group);
    for (const auto& [id, attached] : planning_scene_.getAttachedObjects())
    {
        if (arm_links->hasLinkModel(attached.link_name) && !attached.object.primitives.empty() &&
            attached.object.primitives.front().dimensions.size() == 3)
        {
            held_id     = id;
            held_height = attached.object.primitives.front().dimensions[2];
            held        = attached;
            break;
        }
    }
    if (held_id.empty())
    {
        refuse(
            std::string(Place::Feedback::PHASE_PREPLACE) + ": the " + goal->arm +
            " hand is holding nothing");
        return;
    }

    // An attached body is its own collision entity, so exempting the hand does nothing for it.
    const std::vector<std::string> touchables{ "<octomap>", held_id };
    bool                           lowered  = false;
    const auto                     clean_up = [&] {
        if (lowered)
        {
            backOff(arm, *arm_group);
        }
        setHandContact(arm, touchables, false);
    };
    const auto fail = [&](const std::string& phase, const std::string& why) {
        clean_up();
        result->success = false;
        result->message = phase + ": " + why;
        RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
        goal_handle->abort(result);
    };
    const auto cancelled = [&](const std::string& phase) {
        clean_up();
        result->success = false;
        result->message = phase + ": cancelled";
        goal_handle->canceled(result);
    };

    // A named surface beats a coordinate: a tree writes its coordinates in map, and map-to-odom
    // drift alone exceeds the arm's lateral window.
    std::optional<geometry_msgs::msg::Pose> target;
    std::optional<Detection>                surface;
    if (!goal->surface_object_id.empty())
    {
        // The hand carrying the object often hides the surface, so a recent sighting stands in.
        surface = waitForObject(goal->surface_object_id, place_confirm_timeout_s_);
        if (!surface)
        {
            surface = lastSighting(goal->surface_object_id);
        }
        if (!surface)
        {
            fail(
                Place::Feedback::PHASE_PREPLACE,
                "nothing called '" + goal->surface_object_id + "' on /objects");
            return;
        }
        target = toPlanningFrame(surface->results.front().pose.pose, surface->header.frame_id);
    }
    else
    {
        target = toPlanningFrame(goal->pose.pose, goal->pose.header.frame_id);
    }
    if (!target)
    {
        fail(Place::Feedback::PHASE_PREPLACE, "could not transform the target pose");
        return;
    }
    // A container is aimed at its centre; on a table the object goes where the hand reaches,
    // kept as an offset on the surface so the re-aim below finds the same spot.
    geometry_msgs::msg::Point       spot;
    geometry_msgs::msg::PoseStamped fixed_spot;
    if (surface)
    {
        geometry_msgs::msg::Point reach;
        reach.x = place_reach_m_;
        reach.y = arm.is_left ? place_side_m_ : -place_side_m_;
        spot    = placeOffset(
            *target,
            surface->bbox.size,
            reach,
            place_edge_margin_m_,
            place_container_max_m_);
        target = atOffset(*target, spot);
        target->position.z += 0.5 * (surface->bbox.size.z + held_height);
        // On a table the box is only the part in view, and its centre moves as the robot does:
        // the spot is kept where it was chosen, in the /objects frame.
        if (std::max(surface->bbox.size.x, surface->bbox.size.y) > place_container_max_m_)
        {
            fixed_spot.header = surface->header;
            fixed_spot.pose   = atOffset(surface->results.front().pose.pose, spot);
            fixed_spot.pose.position.z += 0.5 * (surface->bbox.size.z + held_height);
        }
    }
    // The hand keeps the hold the pick made, a generated side grasp or top-down, and carries the
    // object to the target; a top-down hand on a side-held object would turn it over.
    double     turn    = 0.0;
    const auto placing = [&](const geometry_msgs::msg::Pose& object_target) {
        return heldPlaceGoal(*arm_group, arm, held, object_target.position, turn)
            .value_or(graspFrameGoal(object_target, held_height, arm));
    };

    if (goal_handle->is_canceling())
    {
        cancelled(Place::Feedback::PHASE_PREPLACE);
        return;
    }
    feedback->phase = Place::Feedback::PHASE_PREPLACE;
    goal_handle->publish_feedback(feedback);
    // The map has filled in around the carry pose, and the object and the fingers round it sit
    // in the voxels it casts, so the hand and the object stay exempt.
    clearOctomapKeeping(arm, touchables);
    turn = placeTurn(*arm_group, arm, held, target->position);
    if (turn != 0.0)
    {
        RCLCPP_INFO(
            get_logger(),
            "preplace: turning what the hand holds by %.0f deg, as the arm reaches the spot",
            turn * 180.0 / std::numbers::pi);
        clearOctomapKeeping(arm, touchables);  // It filled in again during the search.
    }
    geometry_msgs::msg::Pose place_goal = placing(*target);
    geometry_msgs::msg::Pose preplace   = place_goal;
    preplace.position.z += place_approach_height_m_;
    if (!moveTo(*arm_group, preplace, arm.grasp_frame, "preplace"))
    {
        fail(Place::Feedback::PHASE_PREPLACE, "could not reach the pose above the target");
        return;
    }
    if (!settleOnPose(*arm_group, preplace, arm.grasp_frame, "preplace"))
    {
        fail(Place::Feedback::PHASE_PREPLACE, "the hand would not settle above the target");
        return;
    }
    turn = 0.0;  // The hand is turned: a new aim keeps it as it is.

    // Re-resolved after the reach, since a loaded arm shifts the COM and the gait steps under it.
    // `expected` stays in the /objects frame, where the base's own travel cancels out.
    std::optional<geometry_msgs::msg::Point> expected;
    if (surface)
    {
        std::optional<geometry_msgs::msg::PoseStamped> aim;
        if (!fixed_spot.header.frame_id.empty())
        {
            aim = fixed_spot;
        }
        else if (const auto fresh = lookUpObject(goal->surface_object_id, /*report=*/false))
        {
            aim.emplace();
            aim->header = fresh->header;
            aim->pose   = atOffset(fresh->results.front().pose.pose, spot);
            aim->pose.position.z += 0.5 * (fresh->bbox.size.z + held_height);
        }
        if (aim)
        {
            expected = aim->pose.position;
            if (auto moved = toPlanningFrame(aim->pose, aim->header.frame_id))
            {
                const geometry_msgs::msg::Pose regrasp = placing(*moved);
                const double                   shift   = std::hypot(
                    regrasp.position.x - place_goal.position.x,
                    regrasp.position.y - place_goal.position.y);
                if (shift > kReportShiftM)
                {
                    RCLCPP_INFO(
                        get_logger(),
                        "the base moved %.3f m during the reach; re-aiming",
                        shift);
                }
                target     = moved;
                place_goal = regrasp;
                // The retreat returns here, so it moves with the re-aim.
                preplace = place_goal;
                preplace.position.z += place_approach_height_m_;
            }
        }
    }

    if (goal_handle->is_canceling())
    {
        cancelled(Place::Feedback::PHASE_LOWER);
        return;
    }
    feedback->phase = Place::Feedback::PHASE_LOWER;
    goal_handle->publish_feedback(feedback);
    clearOctomapKeeping(arm, touchables);
    lowered = true;
    // Fingers curled round the object's foot would meet the surface first: the release stops
    // that much higher, and the object drops the rest.
    if (const auto below = handBelowHeldM(*arm_group, arm, held, held_height);
        below && *below + place_finger_clearance_m_ > 0.0)
    {
        const double raise = *below + place_finger_clearance_m_;
        place_goal.position.z += raise;
        preplace.position.z += raise;
        RCLCPP_INFO(
            get_logger(),
            "lower: the fingers reach %.0f mm below the object's base; releasing it %.0f mm up",
            1000.0 * *below,
            1000.0 * raise);
    }
    // A release a little off still lands the object, and the landing check judges it; far off,
    // the hand keeps it rather than dropping it in the air.
    if (!descendOnto(*arm_group, preplace, place_goal, arm.grasp_frame, max_place_offset_m_))
    {
        fail(Place::Feedback::PHASE_LOWER, "could not lower onto the target");
        return;
    }

    if (goal_handle->is_canceling())
    {
        cancelled(Place::Feedback::PHASE_RELEASE);
        return;
    }
    feedback->phase = Place::Feedback::PHASE_RELEASE;
    goal_handle->publish_feedback(feedback);
    if (!moveHandTo(*hand_group, "pinch_ready"))
    {
        fail(Place::Feedback::PHASE_RELEASE, "the hand did not let go");
        return;
    }
    removeFromScene(held_id);

    if (goal_handle->is_canceling())
    {
        cancelled(Place::Feedback::PHASE_RETREAT);
        return;
    }
    feedback->phase = Place::Feedback::PHASE_RETREAT;
    goal_handle->publish_feedback(feedback);
    // Straight up with the hand still exempt: it is wrapped round what it let go of. The map is
    // fresh because the forearm stood in it through the lower and the release.
    clearOctomapKeeping(arm, touchables);
    if (moveStraight(*arm_group, preplace, arm.grasp_frame, "retreat", 0.0) <= 0.0 &&
        !moveTo(*arm_group, preplace, arm.grasp_frame, "retreat"))
    {
        fail(Place::Feedback::PHASE_RETREAT, "could not retreat clear of the object");
        return;
    }
    lowered = false;
    setHandContact(arm, touchables, false);

    // A successful plan says nothing about where the object landed. The hand hid it until the
    // release, so the detector gets a moment to find it again.
    const auto landed = waitForObject(held_id, place_confirm_timeout_s_);
    if (!landed)
    {
        // Lowered to within max_place_offset_m and let go: a detector that cannot pick it out
        // from here is no sign it fell, and a failure would have the tree place again with an
        // empty hand. One seen off the target still fails below.
        RCLCPP_WARN(
            get_logger(),
            "%s is not on /objects after the release; placed, unconfirmed",
            held_id.c_str());
        result->success = true;
        result->message = "placed with the " + goal->arm + " hand; the detector has not seen " +
                          held_id + " since, so where it rests is unconfirmed";
        goal_handle->succeed(result);
        return;
    }
    const geometry_msgs::msg::Point&         aim   = expected ? *expected : target->position;
    std::optional<geometry_msgs::msg::Point> where = landed->results.front().pose.pose.position;
    if (!expected)
    {
        const auto in_planning =
            toPlanningFrame(landed->results.front().pose.pose, landed->header.frame_id);
        where = in_planning ? std::optional(in_planning->position) : std::nullopt;
    }
    if (!where)
    {
        fail(
            Place::Feedback::PHASE_RETREAT,
            held_id + " was found but its pose will not transform, so where it landed cannot be "
                      "confirmed");
        return;
    }
    const double off       = std::hypot(where->x - aim.x, where->y - aim.y, where->z - aim.z);
    bool         on_target = off <= place_tolerance_m_;
    if (!on_target && surface)
    {
        // On a named surface: inside its footprint, and between its floor and just above its top.
        // A radius misjudges containers, whose walls clip the mask and pull it toward the rim.
        const geometry_msgs::msg::Vector3& extent = surface->bbox.size;
        const double                       dx     = std::abs(where->x - aim.x);
        const double                       dy     = std::abs(where->y - aim.y);
        const double                       rise   = where->z - aim.z;
        on_target = dx <= (0.5 * extent.x) + place_footprint_margin_m_ &&
                    dy <= (0.5 * extent.y) + place_footprint_margin_m_ &&
                    std::hypot(dx, dy) <=
                        (0.5 * std::max(extent.x, extent.y)) + place_footprint_margin_m_ &&
                    rise >= -(extent.z + place_tolerance_m_) && rise <= place_tolerance_m_;
    }
    if (!on_target)
    {
        fail(
            Place::Feedback::PHASE_RETREAT,
            std::format(
                "{} ended up {:.3f} m from where it was placed, at ({:.3f} {:.3f} {:.3f}) "
                "against ({:.3f} {:.3f} {:.3f})",
                held_id,
                off,
                where->x,
                where->y,
                where->z,
                aim.x,
                aim.y,
                aim.z));
        return;
    }
    RCLCPP_INFO(get_logger(), "%s came to rest %.3f m from the target", held_id.c_str(), off);

    result->success = true;
    result->message = "placed with the " + goal->arm + " hand";
    goal_handle->succeed(result);
}

void G1ManipulationServer::executeSetArmPosture(
    const std::shared_ptr<GoalHandle<SetArmPosture>>& goal_handle)
{
    const auto goal   = goal_handle->get_goal();
    auto       result = std::make_shared<SetArmPosture::Result>();

    MoveGroup* group = groupFor(goal->group);
    if (group == nullptr)
    {
        result->success = false;
        result->message = "'" + goal->group + "' is not a group this node drives";
        goal_handle->abort(result);
        return;
    }
    if (!moveToNamed(*group, goal->named_target, [&goal_handle] {
            return goal_handle->is_canceling();
        }))
    {
        result->success = false;
        if (goal_handle->is_canceling())
        {
            result->message = "cancelled: the arm holds where it is";
            goal_handle->canceled(result);
            return;
        }
        result->message = "could not reach '" + goal->named_target + "'";
        goal_handle->abort(result);
        return;
    }
    result->success = true;
    result->message = goal->group + " is at " + goal->named_target;
    goal_handle->succeed(result);
}

}  // namespace g1_manipulation
