/**
 * @file approach_action.cpp
 * @brief The approach: walking the object into the arm's reach window.
 */

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <format>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <thread>

#include "g1_locomotion/g1_base_approach_node.hpp"

namespace g1_locomotion
{

ApproachLimits BaseApproachNode::edgeLimits(const ApproachLimits& limits, double edge_y_m) const
{
    ApproachLimits edge = limits;
    edge.target_x_m     = surface_edge_x_m_;
    edge.target_y_m     = edge_y_m;
    return edge;
}

ApproachLimits BaseApproachNode::limitsFor(const ApproachObject::Goal& goal) const
{
    ApproachLimits limits = limits_;
    // The window mirrors with the arm, exactly as the grasp offset does: the right hand
    // works to the pelvis's -y, the left to its +y.
    if (goal.arm == ApproachObject::Goal::ARM_LEFT)
    {
        limits.target_y_m = -limits.target_y_m;
    }
    for (std::size_t i = 0; i < standoff_ids_.size(); ++i)
    {
        if (standoff_ids_[i] == goal.object_id)
        {
            limits.target_x_m = standoff_target_x_[i];
            RCLCPP_INFO(
                get_logger(),
                "'%s' is approached to %.3f rather than the default %.3f",
                goal.object_id.c_str(),
                limits.target_x_m,
                limits_.target_x_m);
            break;
        }
    }
    return limits;
}

void BaseApproachNode::runApproach(const std::shared_ptr<GoalHandleApproach>& handle)
{
    const auto goal   = handle->get_goal();
    auto       result = std::make_shared<ApproachObject::Result>();

    if (goal->arm != ApproachObject::Goal::ARM_LEFT && goal->arm != ApproachObject::Goal::ARM_RIGHT)
    {
        result->message = "locating: arm must be 'left' or 'right', got '" + goal->arm + "'";
        handle->abort(result);
        return;
    }
    const ApproachLimits limits = limitsFor(*goal);

    const double timeout_s = goal->timeout_s > 0.0 ? goal->timeout_s : default_timeout_s_;
    const auto   deadline  = deadlineIn(timeout_s);
    auto         feedback  = std::make_shared<ApproachObject::Feedback>();

    // Fixed up front: chasing the object's bearing would never arrive square to anything.
    const auto start_pose = basePose();
    if (!start_pose)
    {
        result->message = "locating: no base pose";
        handle->abort(result);
        return;
    }
    const double working_yaw =
        goal->use_current_heading ? tf2::getYaw(start_pose->pose.orientation) : goal->working_yaw;

    // Feedback at about 2 Hz, not every tick.
    const int        feedback_every = std::max(1, static_cast<int>(cmd_rate_hz_ / 2.0));
    ApproachProgress progress(stall_progress_m_, stall_s_);
    const auto       began         = std::chrono::steady_clock::now();
    int              tick          = 0;
    int              closings      = 0;  // How often it arrived and coasted back out.
    auto             last_measured = std::chrono::steady_clock::now();
    const auto       blind_for     = [&last_measured] {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - last_measured)
            .count();
    };

    while (rclcpp::ok())
    {
        if (handle->is_canceling())
        {
            publish(0.0, 0.0, 0.0);
            result->message = "closing: cancelled";
            handle->canceled(result);
            return;
        }
        if (std::chrono::steady_clock::now() > deadline)
        {
            publish(0.0, 0.0, 0.0);
            result->message = std::format("closing: gave up after {:.0f} s", timeout_s);
            handle->abort(result);
            return;
        }

        bool       surface = false;
        const auto object  = objectInBase(goal->object_id, &surface);
        const auto here    = basePose();
        if (!object || !here)
        {
            // Stand still without a measurement, for up to lookup_grace_s: TF and detections
            // both drop out briefly.
            publish(0.0, 0.0, 0.0);
            if (blind_for() > lookup_grace_s_)
            {
                result->message = std::format(
                    "locating: no fresh pose for '{}' on /objects after {:.0f} s",
                    goal->object_id,
                    lookup_grace_s_);
                handle->abort(result);
                return;
            }
            std::this_thread::sleep_for(tickPeriod());
            continue;
        }
        last_measured = std::chrono::steady_clock::now();

        // Judged in the base frame, which is what the arm's reach is defined in. A surface is
        // closed on straight ahead, its edge to surface_edge_x_m: anywhere along it will do.
        const ApproachLimits aim   = surface ? edgeLimits(limits, object->point.y) : limits;
        const double heading_error = wrap(working_yaw - tf2::getYaw(here->pose.orientation));
        const auto   command =
            planApproach(object->point.x, object->point.y, heading_error, aim, gait_);

        result->final_x_m         = object->point.x;
        result->final_y_m         = object->point.y;
        feedback->forward_error_m = command.forward_error_m;
        feedback->lateral_error_m = command.lateral_error_m;

        if (command.state == ApproachState::kOvershot)
        {
            publish(0.0, 0.0, 0.0);
            result->message = std::format(
                "closing: the object is {:.2f} m ahead, under the robot's own footprint; "
                "re-stage through Nav2",
                object->point.x);
            handle->abort(result);
            return;
        }
        if (command.state == ApproachState::kInvalid)
        {
            publish(0.0, 0.0, 0.0);
            result->message = "locating: the configured reach window is unusable";
            handle->abort(result);
            return;
        }

        if (command.state == ApproachState::kArrived)
        {
            // Stop, let the stride finish, then re-judge: a coast out of the window is nudged
            // back in sideways, or closed again.
            feedback->phase = ApproachObject::Feedback::PHASE_VERIFYING;
            handle->publish_feedback(feedback);
            decltype(objectInBase(goal->object_id)) settled;
            bool                                    in_reach = false;
            for (int nudges = 0;; ++nudges)
            {
                settle();
                settled = objectInBase(goal->object_id, &surface);
                if (!settled)
                {
                    break;
                }
                const ApproachLimits held = surface ? edgeLimits(limits, settled->point.y) : limits;
                in_reach         = settledInReach(settled->point.x, settled->point.y, held);
                const auto nudge = in_reach ?
                                       std::nullopt :
                                       planNudge(settled->point.x, settled->point.y, held, gait_);
                if (!nudge || nudges >= max_nudges_ || handle->is_canceling() ||
                    std::chrono::steady_clock::now() > deadline)
                {
                    break;
                }
                RCLCPP_INFO(
                    get_logger(),
                    "settled just outside the window sideways at (%.3f, %.3f); nudging %+.2f m/s "
                    "for %.2f s",
                    settled->point.x,
                    settled->point.y,
                    nudge->vy_mps,
                    nudge->seconds);
                pulse(0.0, nudge->vy_mps, nudge->seconds);
            }
            // The settle took its time: closing again starts its own watch.
            progress = ApproachProgress(stall_progress_m_, stall_s_);
            if (!settled)
            {
                continue;
            }
            result->final_x_m = settled->point.x;
            result->final_y_m = settled->point.y;
            if (!in_reach && ++closings < max_closings_)
            {
                RCLCPP_INFO(
                    get_logger(),
                    "coasted back out of the window to (%.3f, %.3f); closing again",
                    settled->point.x,
                    settled->point.y);
                continue;
            }
            const std::string why =
                in_reach ? std::string() :
                           whyOutOfReach(
                               settled->point.x,
                               settled->point.y,
                               surface ? edgeLimits(limits, settled->point.y) : limits);
            if (!why.empty())
            {
                result->message = std::format(
                    "closing: still at ({:.2f}, {:.2f}) after {} tries, {}",
                    settled->point.x,
                    settled->point.y,
                    closings,
                    why);
                handle->abort(result);
                return;
            }

            result->success = true;
            result->message =
                std::format("the object is at ({:.3f}, {:.3f})", settled->point.x, settled->point.y);
            RCLCPP_INFO(get_logger(), "%s", result->message.c_str());
            handle->succeed(result);
            return;
        }

        if (tick % feedback_every == 0)
        {
            feedback->phase = ApproachObject::Feedback::PHASE_CLOSING;
            handle->publish_feedback(feedback);
            RCLCPP_INFO(
                get_logger(),
                "closing: forward %+.3f, lateral %+.3f, heading %+.1f deg -> "
                "(%.2f, %.2f, %.2f)",
                command.forward_error_m,
                command.lateral_error_m,
                heading_error * 180.0 / M_PI,
                command.vx_mps,
                command.vy_mps,
                command.yaw_rate_rps);
        }
        ++tick;

        // Blocked short of the object, as by a chair, it would walk on the spot until its deadline.
        const double now_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
        if (progress.stalled(command.forward_error_m, command.lateral_error_m, now_s))
        {
            publish(0.0, 0.0, 0.0);
            result->message = std::format(
                "closing: no closer for {:.0f} s, {:.2f} m short: something may block the way",
                stall_s_,
                progress.closestM());
            handle->abort(result);
            return;
        }

        publish(command.vx_mps, command.vy_mps, command.yaw_rate_rps);
        std::this_thread::sleep_for(tickPeriod());
    }

    publish(0.0, 0.0, 0.0);
    result->message = "closing: shutting down";
    handle->abort(result);
}

}  // namespace g1_locomotion
