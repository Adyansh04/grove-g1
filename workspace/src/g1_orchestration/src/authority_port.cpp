/**
 * @file authority_port.cpp
 * @brief The controller_manager implementation of AuthorityPort.
 */

#include "g1_orchestration/authority_port.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <format>
#include <rclcpp/wait_for_message.hpp>
#include <stdexcept>
#include <utility>

#include "g1_orchestration/arm_authority.hpp"
#include "g1_orchestration/service_leaf.hpp"

namespace g1_orchestration
{

namespace
{

bool closed(const sensor_msgs::msg::JointState& joints, const std::vector<FingerJoint>& fingers)
{
    bool read = false;
    for (const auto& [name, closed_rad] : fingers)
    {
        const auto at = std::ranges::find(joints.name, name);
        const auto i  = static_cast<std::size_t>(at - joints.name.begin());
        if (at == joints.name.end() || i >= joints.position.size())
        {
            continue;
        }
        // A reading that is not a number says nothing, and a hand is trusted empty only on one.
        if (!std::isfinite(joints.position[i]) || std::abs(joints.position[i]) > closed_rad)
        {
            return true;
        }
        read = true;
    }
    return !read;
}

}  // namespace

Fingers declareFingers(rclcpp::Node& node)
{
    const auto closed_rad =
        node.declare_parameter<std::vector<double>>("finger_closed_rad", { 0.3, 0.3, 0.1, 0.1 });
    if (std::ranges::any_of(closed_rad, [](double rad) { return !(rad > 0.0); }))
    {
        throw std::invalid_argument("finger_closed_rad must be above 0 for every joint");
    }
    const auto joints = [&](const char* parameter, const std::vector<std::string>& fallback) {
        const auto names = node.declare_parameter<std::vector<std::string>>(parameter, fallback);
        if (names.size() != closed_rad.size())
        {
            throw std::invalid_argument(std::format(
                "finger_closed_rad has {} values for the {} joints of {}",
                closed_rad.size(),
                names.size(),
                parameter));
        }
        std::vector<FingerJoint> out;
        out.reserve(names.size());
        for (std::size_t i = 0; i < names.size(); ++i)
        {
            out.push_back({ .name = names[i], .closed_rad = closed_rad[i] });
        }
        return out;
    };
    Fingers fingers;
    fingers.left = joints(
        "left_finger_joints",
        { "left_hand_index_0_joint",
          "left_hand_middle_0_joint",
          "L_index_proximal_joint",
          "L_middle_proximal_joint" });
    fingers.right = joints(
        "right_finger_joints",
        { "right_hand_index_0_joint",
          "right_hand_middle_0_joint",
          "R_index_proximal_joint",
          "R_middle_proximal_joint" });
    fingers.timeout_s = node.declare_parameter<double>("finger_read_timeout_s", 2.0);
    if (!(fingers.timeout_s > 0.0))
    {
        throw std::invalid_argument("finger_read_timeout_s must be above 0");
    }
    return fingers;
}

ClosedHands closedHands(const sensor_msgs::msg::JointState& joints, const Fingers& fingers)
{
    return { .left = closed(joints, fingers.left), .right = closed(joints, fingers.right) };
}

ControllerManagerAuthority::ControllerManagerAuthority(
    rclcpp::Logger logger, double timeout_s, Fingers fingers, std::function<bool()> stopped)
  : logger_(std::move(logger))
  , timeout_s_(timeout_s)
  , fingers_(std::move(fingers))
  , stopped_(std::move(stopped))
{}

Acquired ControllerManagerAuthority::acquire() { return acquireArm(logger_, timeout_s_, stopped_); }

bool ControllerManagerAuthority::release()
{
    // Called on the way out of a mission, so an escaping exception would skip what follows.
    try
    {
        return releaseArm(logger_, timeout_s_);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(logger_, "the arms may still be acquired: release threw: %s", e.what());
        return false;
    }
}

ClosedHands ControllerManagerAuthority::closedHands()
{
    // One message on a node of its own, as the other calls do: the joint states stream at the
    // control rate, too often to keep for a reading taken once per release.
    sensor_msgs::msg::JointState joints;
    try
    {
        if (rclcpp::wait_for_message(
                joints,
                makeClientNode("g1_arm_authority_fingers"),
                "/joint_states",
                std::chrono::duration<double>(fingers_.timeout_s),
                rclcpp::SensorDataQoS()))
        {
            return g1_orchestration::closedHands(joints, fingers_);
        }
        RCLCPP_WARN(logger_, "no /joint_states: both hands count as closed");
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(logger_, "reading the fingers threw: %s; both hands count as closed", e.what());
    }
    return { .left = true, .right = true };
}

bool releaseUnlessHolding(const rclcpp::Logger& logger, double timeout_s, const Fingers& fingers)
{
    ControllerManagerAuthority authority(logger, timeout_s, fingers);
    const ClosedHands          closed = authority.closedHands();
    if (closed.left || closed.right)
    {
        RCLCPP_WARN(
            logger,
            "keeping the arms: the %s may hold something, and a released hand drops it; release "
            "them once it is empty (g1_bringup deactivate_arm.launch.py)",
            closed.left && closed.right ? "two hands" : (closed.left ? "left hand" : "right hand"));
        return false;
    }
    return authority.release();
}

}  // namespace g1_orchestration
