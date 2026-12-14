/**
 * @file world_model_leaves.cpp
 * @brief Ports and ticks of the G1's own world model leaves: ResolveTarget and TurnTo.
 */

#include "g1_orchestration/skills/world_model_leaves.hpp"

#include <algorithm>
#include <canopy_msgs/srv/get_approach_pose.hpp>
#include <cmath>
#include <memory>
#include <mutex>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "g1_orchestration/ports.hpp"

namespace g1_orchestration
{

namespace
{

constexpr const char* kWorldModel = "/canopy";

double yawOf(const geometry_msgs::msg::Quaternion& q)
{
    return std::atan2(2.0 * ((q.w * q.z) + (q.x * q.y)), 1.0 - (2.0 * ((q.y * q.y) + (q.z * q.z))));
}

/// One TF listener for every TurnTo in the process, on the tree's node. It goes at
/// rclcpp::shutdown: left to the static destructors, rmw_zenoh aborts the process at exit.
std::shared_ptr<tf2_ros::Buffer> sharedTf(const rclcpp::Node::SharedPtr& node)
{
    static std::mutex                                  mutex;
    static std::shared_ptr<tf2_ros::Buffer>            buffer;
    static std::shared_ptr<tf2_ros::TransformListener> listener;
    const std::lock_guard<std::mutex>                  lock(mutex);
    if (buffer == nullptr)
    {
        buffer   = std::make_shared<tf2_ros::Buffer>(node->get_clock());
        listener = std::make_shared<tf2_ros::TransformListener>(*buffer);
        node->get_node_base_interface()->get_context()->add_pre_shutdown_callback([] {
            const std::lock_guard<std::mutex> release(mutex);
            listener.reset();
        });
    }
    return buffer;
}

}  // namespace

ResolveTarget::ResolveTarget(
    const std::string& name, const BT::NodeConfig& config, RosContext context)
  : ServiceLeaf(name, config, std::move(context))
{}

BT::PortsList ResolveTarget::providedPorts()
{
    return {
        ports::serviceTimeout(10.0, "Service budget."),
        BT::InputPort<std::string>("target", "An object id, a room, or a label to search for."),
        BT::InputPort<std::string>("room", "", "Narrows a label search to one room."),
        BT::InputPort<double>(
            "standoff",
            0.0,
            "Distance from the target's footprint, m; 0 for the default."),
        BT::InputPort<std::string>(
            "service",
            std::string(kWorldModel) + "/get_approach_pose",
            "The world model's service."),
        BT::OutputPort<Station>("goal", "A reachable pose facing the target."),
        BT::OutputPort<double>(
            "yaw",
            "The goal's heading, map frame, for a TurnTo after the walk: Nav2 stops short of it."),
        BT::OutputPort<std::string>("target_id", "What it resolved to."),
    };
}

BT::NodeStatus ResolveTarget::call()
{
    using Service      = canopy_msgs::srv::GetApproachPose;
    auto       request = std::make_shared<Service::Request>();
    const auto target  = getInput<std::string>("target");
    if (!target || target->empty())
    {
        RCLCPP_ERROR(node_->get_logger(), "[%s] no target given", name().c_str());
        setFailureText("no target was given");
        return BT::NodeStatus::FAILURE;
    }
    request->target     = *target;
    request->room       = getInput<std::string>("room").value_or("");
    request->standoff   = static_cast<float>(getInput<double>("standoff").value_or(0.0));
    const auto response = callService<Service>(
        makeClientNode("g1_resolve_target_client"),
        getInput<std::string>("service").value_or(std::string(kWorldModel) + "/get_approach_pose"),
        request,
        getInput<double>("timeout_s").value_or(10.0),
        stopFlag());
    if (response == nullptr || !response->success)
    {
        const std::string why =
            response == nullptr ? "the world model did not answer" : response->message;
        RCLCPP_ERROR(
            node_->get_logger(),
            "[%s] cannot resolve '%s': %s",
            name().c_str(),
            target->c_str(),
            why.c_str());
        setFailureText("cannot resolve '" + *target + "': " + why);
        return BT::NodeStatus::FAILURE;
    }
    const auto&  pose = response->pose.pose;
    const double yaw  = yawOf(pose.orientation);
    setOutput("goal", Station{ pose.position.x, pose.position.y, yaw });
    setOutput("yaw", yaw);
    setOutput("target_id", response->target_id);
    RCLCPP_INFO(
        node_->get_logger(),
        "[%s] '%s' -> %s at (%.2f, %.2f)",
        name().c_str(),
        target->c_str(),
        response->message.c_str(),
        pose.position.x,
        pose.position.y);
    return BT::NodeStatus::SUCCESS;
}

TurnTo::TurnTo(const std::string& name, const BT::NodeConfig& config, RosContext context)
  : RosActionNode(name, config, std::move(context), "/spin")
{
    sharedTf(node_);
}

BT::PortsList TurnTo::providedPorts()
{
    return providedBasicPorts({
        BT::InputPort<double>("yaw", "Heading to face, rad, in `frame`."),
        BT::InputPort<std::string>("frame", "map", "Frame of `yaw`."),
        BT::InputPort<std::string>("base_frame", "base_footprint", "The robot's base frame."),
        BT::InputPort<double>(
            "yaw_rate",
            0.4,
            "Yaw rate, rad/s, the gait holds while turning: below what the spin asks for, since "
            "the controller caps it. Sizes the spin's time allowance."),
        BT::InputPort<double>(
            "slack_s",
            8.0,
            "Seconds the allowance adds for the turn to start and settle."),
    });
}

bool TurnTo::fillGoal(Goal& goal)
{
    const auto yaw = getInput<double>("yaw");
    if (!yaw)
    {
        RCLCPP_ERROR(node_->get_logger(), "[%s] %s", name().c_str(), yaw.error().c_str());
        return false;
    }
    // A NaN or infinite yaw would make the target and the time allowed NaN too.
    if (!std::isfinite(*yaw))
    {
        setFailureText("yaw takes a finite number");
        return false;
    }
    const std::string frame   = getInput<std::string>("frame").value_or("map");
    const std::string base    = getInput<std::string>("base_frame").value_or("base_footprint");
    double            now_yaw = 0.0;
    try
    {
        now_yaw = yawOf(
            sharedTf(node_)->lookupTransform(frame, base, tf2::TimePointZero).transform.rotation);
    }
    catch (const tf2::TransformException& error)
    {
        RCLCPP_ERROR(
            node_->get_logger(),
            "[%s] no %s -> %s: %s",
            name().c_str(),
            frame.c_str(),
            base.c_str(),
            error.what());
        return false;
    }
    const double turn = std::remainder(*yaw - now_yaw, 2.0 * M_PI);
    goal.target_yaw   = static_cast<float>(turn);
    // Floored so a zero, negative or NaN port cannot make the allowance infinite or negative.
    const double rate   = std::max(0.05, getInput<double>("yaw_rate").value_or(0.4));
    const double slack  = std::max(0.0, getInput<double>("slack_s").value_or(8.0));
    goal.time_allowance = rclcpp::Duration::from_seconds(slack + (std::abs(turn) / rate));
    return true;
}

BT::NodeStatus TurnTo::judgeResult(const WrappedResult& result)
{
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED)
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] spin did not finish", name().c_str());
        const bool said = result.result && !result.result->error_msg.empty();
        setFailureText(
            said ? "the turn did not finish: " + result.result->error_msg :
                   "the turn did not finish: " + describeResultCode(result.code));
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}

}  // namespace g1_orchestration
