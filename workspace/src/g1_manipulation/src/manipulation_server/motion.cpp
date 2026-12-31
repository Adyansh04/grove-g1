/**
 * @file motion.cpp
 * @brief Moving the arm: planning, straight lines, settling above a target and descending.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/msg/contact_information.hpp>
#include <optional>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <thread>
#include <vector>

#include "g1_manipulation/g1_manipulation_server_node.hpp"

namespace g1_manipulation
{

namespace
{

// move_group answers a state check within milliseconds; this only guards a stalled server.
constexpr auto kStateCheckTimeout = std::chrono::seconds(2);
// m. A hand left this far above its goal by a line walked to its end is resting on something: an
// arm only sags below a goal, never above it.
constexpr double kBlockedRiseM = 0.010;

/// @p state as a change to the scene's own: a full one would take what the hands hold off them.
moveit_msgs::msg::RobotState asChange(const moveit::core::RobotState& state)
{
    moveit_msgs::msg::RobotState message;
    moveit::core::robotStateToRobotStateMsg(state, message, /*copy_attached_bodies=*/false);
    message.is_diff = true;
    return message;
}

}  // namespace

void G1ManipulationServer::setStartStateInBounds(MoveGroup& group)
{
    const auto state = group.getCurrentState();
    if (!state)
    {
        group.setStartStateToCurrentState();
        return;
    }
    moveit::core::RobotState bounded(*state);
    bounded.enforceBounds(bounded.getRobotModel()->getJointModelGroup(group.getName()));
    group.setStartState(asChange(bounded));
}

std::optional<geometry_msgs::msg::Point> G1ManipulationServer::residualTo(
    MoveGroup& group, const geometry_msgs::msg::Pose& pose, const std::string& link,
    const std::string& what)
{
    geometry_msgs::msg::TransformStamped here;
    try
    {
        here = tf_buffer_.lookupTransform(
            group.getPlanningFrame(),
            link,
            tf2::TimePointZero,
            tf2::durationFromSec(0.5));
    }
    catch (const tf2::TransformException& e)
    {
        RCLCPP_WARN(get_logger(), "%s: cannot measure %s: %s", what.c_str(), link.c_str(), e.what());
        return std::nullopt;
    }
    geometry_msgs::msg::Point residual;
    residual.x = pose.position.x - here.transform.translation.x;
    residual.y = pose.position.y - here.transform.translation.y;
    residual.z = pose.position.z - here.transform.translation.z;
    return residual;
}

double G1ManipulationServer::moveStraight(
    MoveGroup& group, const geometry_msgs::msg::Pose& pose, const std::string& link,
    const std::string& what, double min_fraction, const Cancelled& cancelled)
{
    setStartStateInBounds(group);
    const std::string previous_tip = group.getEndEffectorLink();
    group.setEndEffectorLink(link);
    moveit_msgs::msg::RobotTrajectory           path;
    const std::vector<geometry_msgs::msg::Pose> waypoints{ pose };
    const double                                fraction =
        group.computeCartesianPath(waypoints, cartesian_step_m_, path, /*avoid_collisions=*/true);
    group.setEndEffectorLink(previous_tip);
    if (fraction <= 0.0)
    {
        RCLCPP_WARN(
            get_logger(),
            "%s: the straight line cannot start: %s",
            what.c_str(),
            touchingNow(group).c_str());
        return fraction;
    }
    if (fraction < min_fraction)
    {
        return fraction;
    }
    if (stopAsked(cancelled))
    {
        return 0.0;
    }
    MoveGroup::Plan plan;
    plan.trajectory = path;
    if (group.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_WARN(get_logger(), "%s: the straight line would not execute", what.c_str());
        return 0.0;
    }
    // execute() returns before the arm has sagged into its steady-state error.
    std::this_thread::sleep_for(std::chrono::duration<double>(settle_wait_s_));
    return fraction;
}

std::string G1ManipulationServer::touchingNow(MoveGroup& group)
{
    const moveit::core::RobotStatePtr now = group.getCurrentState(1.0);
    if (now == nullptr)
    {
        return "no current state to check";
    }
    const std::optional<std::string> found = touching(*now, group.getName());
    if (!found)
    {
        return "the state check could not be asked";
    }
    return found->empty() ? "nothing; the path is blocked further on or out of reach" : *found;
}

std::optional<std::string>
G1ManipulationServer::touching(const moveit::core::RobotState& state, const std::string& group_name)
{
    if (!check_state_->wait_for_service(std::chrono::milliseconds(200)))
    {
        return std::nullopt;
    }
    auto request         = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
    request->group_name  = group_name;
    request->robot_state = asChange(state);
    auto answer          = check_state_->async_send_request(request);
    if (answer.wait_for(kStateCheckTimeout) != std::future_status::ready)
    {
        return std::nullopt;
    }
    const auto response = answer.get();
    if (response->valid)
    {
        return std::string();
    }
    std::string pairs;
    for (const moveit_msgs::msg::ContactInformation& contact : response->contacts)
    {
        const std::string pair = contact.contact_body_1 + " on " + contact.contact_body_2;
        if (pairs.find(pair) == std::string::npos)
        {
            pairs += (pairs.empty() ? "" : "; ") + pair;
        }
    }
    return pairs.empty() ? "a state outside its bounds or constraints" : pairs;
}

geometry_msgs::msg::Pose G1ManipulationServer::stagingPose(
    const geometry_msgs::msg::Pose& pregrasp, const geometry_msgs::msg::Pose& grasp) const
{
    const double axis_length = std::hypot(
        pregrasp.position.x - grasp.position.x,
        pregrasp.position.y - grasp.position.y,
        pregrasp.position.z - grasp.position.z);
    if (axis_length <= 0.0)
    {
        return grasp;
    }
    const double             scale   = reaim_clearance_m_ / axis_length;
    geometry_msgs::msg::Pose staging = grasp;
    staging.position.x += (pregrasp.position.x - grasp.position.x) * scale;
    staging.position.y += (pregrasp.position.y - grasp.position.y) * scale;
    staging.position.z += (pregrasp.position.z - grasp.position.z) * scale;
    return staging;
}

void G1ManipulationServer::backOff(
    const ArmContext& arm, MoveGroup& group, const Cancelled& cancelled)
{
    geometry_msgs::msg::Pose clear = group.getCurrentPose(arm.grasp_frame).pose;
    clear.position.z += reaim_clearance_m_;
    moveStraight(group, clear, arm.grasp_frame, "back off", 0.0, cancelled);
}

bool G1ManipulationServer::descendOnto(
    MoveGroup& group, const geometry_msgs::msg::Pose& pregrasp,
    const geometry_msgs::msg::Pose& grasp, const std::string& link, double max_offset_m,
    const Cancelled& cancelled)
{
    if (stagingPose(pregrasp, grasp).position == grasp.position)
    {
        RCLCPP_ERROR(get_logger(), "approach: the pregrasp and the grasp are the same pose");
        return false;
    }

    geometry_msgs::msg::Pose commanded = grasp;
    for (int attempt = 0; attempt <= settle_attempts_; ++attempt)
    {
        // A stop cuts the line short, which reads like one that ran out: no other after it.
        if (stopAsked(cancelled))
        {
            return false;
        }
        const geometry_msgs::msg::Pose staging = stagingPose(pregrasp, commanded);
        if (attempt > 0)
        {
            // Straight back up the axis first: a planned move from grasp height can sweep the
            // object aside.
            geometry_msgs::msg::Pose raised = commanded;
            raised.position                 = group.getCurrentPose(link).pose.position;
            raised.position.x += staging.position.x - commanded.position.x;
            raised.position.y += staging.position.y - commanded.position.y;
            raised.position.z += staging.position.z - commanded.position.z;
            moveStraight(group, raised, link, "back up", 0.0, cancelled);
        }
        // Planned, because a retry needs a fresh arm configuration to stop the line truncating
        // in the same place. The first attempt skips it when the caller already staged.
        const auto to_staging = residualTo(group, staging, link, "re-stage");
        const bool staged =
            attempt == 0 && to_staging &&
            std::hypot(to_staging->x, to_staging->y, to_staging->z) <= settle_tolerance_m_;
        if (!staged && !moveTo(group, staging, link, "re-stage", cancelled))
        {
            RCLCPP_WARN(get_logger(), "approach: could not re-stage; descending from here");
        }

        const double walked   = moveStraight(group, commanded, link, "approach", 0.0, cancelled);
        const auto   residual = residualTo(group, grasp, link, "approach");
        if (!residual)
        {
            return false;
        }
        const double error = std::hypot(residual->x, residual->y, residual->z);
        if (!std::isfinite(error))
        {
            RCLCPP_ERROR(get_logger(), "approach: the hand's position is not finite");
            return false;
        }
        if (error <= settle_tolerance_m_)
        {
            RCLCPP_INFO(
                get_logger(),
                "approach: on the grasp pose to %.0f mm after %d descent(s)",
                error * 1000.0,
                attempt + 1);
            return true;
        }
        if (attempt == settle_attempts_)
        {
            // Past max_offset_m the object cannot be between the fingers.
            if (error > max_offset_m)
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "approach: %.0f mm off after %d descents, past the %.0f mm the hand can still "
                    "close over; not closing on air",
                    error * 1000.0,
                    attempt + 1,
                    max_offset_m * 1000.0);
                return false;
            }
            RCLCPP_WARN(
                get_logger(),
                "approach: still %.0f mm off after %d descents; closing from there",
                error * 1000.0,
                attempt + 1);
            return true;
        }
        // Overshoot only what the arm failed to hold. A line that ran out early has its unwalked
        // rest in the residual, and adding that aims the hand into the surface.
        if (walked >= 1.0)
        {
            // Pushing on would press the fingers into the object or the table below them.
            if (residual->z < -kBlockedRiseM)
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "approach: the hand stopped %.0f mm above the grasp at the end of its line; "
                    "something is under it, so it goes no lower",
                    -residual->z * 1000.0);
                return false;
            }
            RCLCPP_INFO(
                get_logger(),
                "approach: %.0f mm off, re-aiming by (%+.0f %+.0f %+.0f) mm",
                error * 1000.0,
                residual->x * 1000.0,
                residual->y * 1000.0,
                residual->z * 1000.0);
            commanded.position.x += residual->x;
            commanded.position.y += residual->y;
            // Up for sag only: never aimed below the grasp the clearance check passed.
            commanded.position.z = std::max(grasp.position.z, commanded.position.z + residual->z);
        }
        else
        {
            RCLCPP_WARN(
                get_logger(),
                "approach: the straight line ran out %.0f%% in, %.0f mm short; starting it again",
                walked * 100.0,
                error * 1000.0);
        }
    }
    return true;
}

bool G1ManipulationServer::settleOnPose(
    MoveGroup& group, const geometry_msgs::msg::Pose& pose, const std::string& link,
    const std::string& what, const Cancelled& cancelled)
{
    // Re-commanding the residual beats raising gains, which the balance controller shares.
    geometry_msgs::msg::Pose commanded = pose;
    // One more measurement than nudges, so the last nudge is checked too.
    for (int attempt = 0; attempt <= settle_attempts_; ++attempt)
    {
        if (stopAsked(cancelled))
        {
            return false;
        }
        const auto residual = residualTo(group, pose, link, what);
        if (!residual)
        {
            return false;
        }
        const double error = std::hypot(residual->x, residual->y, residual->z);
        if (error <= settle_tolerance_m_)
        {
            RCLCPP_INFO(
                get_logger(),
                "%s: settled %.0f mm from the grasp pose after %d nudge(s)",
                what.c_str(),
                error * 1000.0,
                attempt);
            return true;
        }
        if (attempt == settle_attempts_)
        {
            break;
        }
        // The next target droops by about the same amount, so it lands on the one asked for.
        commanded.position.x += residual->x;
        commanded.position.y += residual->y;
        commanded.position.z += residual->z;
        RCLCPP_INFO(
            get_logger(),
            "%s: %.0f mm short, nudging (%+.0f %+.0f %+.0f) mm",
            what.c_str(),
            error * 1000.0,
            residual->x * 1000.0,
            residual->y * 1000.0,
            residual->z * 1000.0);
        // A straight line only: re-planning a small correction discards the arm's configuration.
        if (moveStraight(group, commanded, link, what + " settle", 0.0, cancelled) <= 0.0 &&
            !stopAsked(cancelled))
        {
            RCLCPP_WARN(
                get_logger(),
                "%s: no straight line to the correction; carrying on",
                what.c_str());
            return true;
        }
    }
    RCLCPP_WARN(
        get_logger(),
        "%s: gave up nudging after %d attempts; carrying on from where it is",
        what.c_str(),
        settle_attempts_);
    return true;
}

bool G1ManipulationServer::moveTo(
    MoveGroup& group, const geometry_msgs::msg::Pose& pose, const std::string& link,
    const std::string& what, const Cancelled& cancelled)
{
    // The goal is for `link`, which is not the group's own tip.
    group.setPoseTarget(pose, link);
    return moveToTarget(group, what, cancelled);
}

bool G1ManipulationServer::moveToPregrasp(
    MoveGroup& group, const GraspPlan& plan, const std::string& link, const Cancelled& cancelled)
{
    if (!plan.arm_at_pregrasp.empty())
    {
        group.setJointValueTarget(plan.arm_at_pregrasp);
        if (moveToTarget(group, "pregrasp", cancelled))
        {
            return true;
        }
    }
    return moveTo(group, plan.pregrasp, link, "pregrasp", cancelled);
}

bool G1ManipulationServer::moveToTarget(
    MoveGroup& group, const std::string& what, const Cancelled& cancelled)
{
    if (stopAsked(cancelled))
    {
        return false;
    }
    setStartStateInBounds(group);
    MoveGroup::Plan plan;
    const auto      planned = planWithinBudget(group, plan);
    if (planned != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(get_logger(), "%s: planning failed (%d)", what.c_str(), planned.val);
        return false;
    }
    // A stop that came while planning.
    if (stopAsked(cancelled))
    {
        return false;
    }
    const auto executed = group.execute(plan);
    if (executed != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(
            get_logger(),
            "%s: execution failed (%d). The usual cause is the arm not being acquired; run "
            "g1_bringup's activate_arm first.",
            what.c_str(),
            executed.val);
        return false;
    }
    return true;
}

bool G1ManipulationServer::moveToNamed(
    MoveGroup& group, const std::string& named_target, const Cancelled& cancelled)
{
    setStartStateInBounds(group);
    if (!group.setNamedTarget(named_target))
    {
        RCLCPP_ERROR(
            get_logger(),
            "'%s' is not a named pose of group '%s'",
            named_target.c_str(),
            group.getName().c_str());
        return false;
    }

    // Plan then execute, not move(): move() re-validates against every octomap update, and the
    // arm's own fresh voxels invalidate it constantly.
    MoveGroup::Plan plan;
    const auto      planned = planWithinBudget(group, plan);
    if (planned != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(get_logger(), "'%s': planning failed (%d)", named_target.c_str(), planned.val);
        return false;
    }
    // A cancel that came while planning, such as a pause, holds the arm before it moves.
    if (stopAsked(cancelled))
    {
        return false;
    }
    return group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
}

moveit::core::MoveItErrorCode
G1ManipulationServer::planWithinBudget(MoveGroup& group, MoveGroup::Plan& plan)
{
    using Clock         = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::duration<double>(planning_time_s_);
    moveit::core::MoveItErrorCode result = moveit::core::MoveItErrorCode::FAILURE;
    for (int attempt = 1; attempt <= planning_attempts_; ++attempt)
    {
        const double remaining_s = std::chrono::duration<double>(deadline - Clock::now()).count();
        if (remaining_s <= 0.0)
        {
            break;
        }
        group.setPlanningTime(remaining_s);
        result = group.plan(plan);
        if (result == moveit::core::MoveItErrorCode::SUCCESS)
        {
            break;
        }
        RCLCPP_WARN(
            get_logger(),
            "%s: plan %d of %d failed (%d) with %.1f s of budget left",
            group.getName().c_str(),
            attempt,
            planning_attempts_,
            result.val,
            std::chrono::duration<double>(deadline - Clock::now()).count());
    }
    group.setPlanningTime(planning_time_s_);
    return result;
}

}  // namespace g1_manipulation
