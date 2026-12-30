/**
 * @file start_pose_node.cpp
 * @brief Has AMCL find where the robot stands before it walks.
 *
 * AMCL takes its `initial_pose` as exact and weighs scans only while the robot moves, so a robot
 * that starts a little beside that pose is taken to be on it for as long as it stands. This gives
 * AMCL the pose again with the doubt it deserves, has it weigh scans on the spot, and exits. AMCL
 * starts with its transform held back (`tf_broadcast` in localization.yaml) and sends it once this
 * has the pose, so nothing is mapped or planned from a wrong start.
 */

#include <chrono>
#include <cmath>
#include <cstdint>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <memory>
#include <nav2_msgs/srv/set_initial_pose.hpp>
#include <numbers>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/empty.hpp>
#include <string>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <type_traits>
#include <utility>

namespace g1_navigation
{
namespace
{

using geometry_msgs::msg::PoseWithCovarianceStamped;
using lifecycle_msgs::msg::State;
using lifecycle_msgs::srv::GetState;
using nav2_msgs::srv::SetInitialPose;
using std_srvs::srv::Empty;
using namespace std::chrono_literals;

class StartPose : public rclcpp::Node
{
public:
    StartPose()
      : rclcpp::Node("g1_start_pose")
      , position_std_m_(declare_parameter<double>("position_std_m", 0.5))
      , yaw_std_rad_(declare_parameter<double>("yaw_std_rad", 0.26))
      , scans_(declare_parameter<int>("scans", 30))
      , state_(create_client<GetState>("amcl/get_state"))
      , set_pose_(create_client<SetInitialPose>("set_initial_pose"))
      , update_(create_client<Empty>("request_nomotion_update"))
      , amcl_(std::make_shared<rclcpp::AsyncParametersClient>(this, "amcl"))
      , pose_sub_(create_subscription<PoseWithCovarianceStamped>(
            "amcl_pose", rclcpp::QoS(1).reliable().transient_local(),
            [this](PoseWithCovarianceStamped::ConstSharedPtr pose) { found_ = std::move(pose); }))
    {}

    /// Blocks until AMCL has weighed the scans, or the context shuts down.
    void run()
    {
        executor_.add_node(shared_from_this());
        // An inactive AMCL drops the pose for its own on activation.
        while (rclcpp::ok())
        {
            const auto state = ask(*state_, [this] {
                return state_->async_send_request(std::make_shared<GetState::Request>());
            });
            if (state && (*state)->current_state.id == State::PRIMARY_STATE_ACTIVE)
            {
                break;
            }
            executor_.spin_once(100ms);
        }
        const auto start = startPose();
        if (!start || !ask(*set_pose_, [&] { return set_pose_->async_send_request(start); }))
        {
            return;
        }
        for (std::int64_t weighed = 0; weighed < scans_ && rclcpp::ok();)
        {
            found_.reset();
            ask(*update_,
                [this] { return update_->async_send_request(std::make_shared<Empty::Request>()); });
            // No pose without a scan and odometry, which may start long after AMCL.
            const auto until = std::chrono::steady_clock::now() + 1s;
            while (rclcpp::ok() && !found_ && std::chrono::steady_clock::now() < until)
            {
                executor_.spin_once(20ms);
            }
            weighed += found_ ? 1 : 0;
        }
        if (sendTransform() && found_)
        {
            const auto&  given = start->pose.pose.pose;
            const auto&  found = found_->pose.pose;
            const double turn  = std::remainder(
                tf2::getYaw(found.orientation) - tf2::getYaw(given.orientation),
                2.0 * std::numbers::pi);
            RCLCPP_INFO(
                get_logger(),
                "the robot stands at (%.2f, %.2f), %.2f m and %.0f degrees off its given start",
                found.position.x,
                found.position.y,
                std::hypot(found.position.x - given.position.x, found.position.y - given.position.y),
                turn * 180.0 / std::numbers::pi);
        }
    }

private:
    /// What the future that @p send returns brings, sent again until it comes; none at shutdown.
    template <typename Client, typename Send>
    auto ask(Client& client, const Send& send) -> std::optional<std::decay_t<decltype(send().get())>>
    {
        while (rclcpp::ok())
        {
            if (!client.wait_for_service(1s))
            {
                continue;
            }
            auto answer = send();
            if (executor_.spin_until_future_complete(answer, 2s) ==
                rclcpp::FutureReturnCode::SUCCESS)
            {
                return answer.get();
            }
        }
        return std::nullopt;
    }

    /// Has AMCL send its transform; false at shutdown.
    bool sendTransform()
    {
        return ask(*amcl_,
                   [&] {
                       return amcl_->set_parameters({ rclcpp::Parameter("tf_broadcast", true) });
                   })
            .has_value();
    }

    /// AMCL's own `initial_pose` with this node's doubt; null at shutdown.
    SetInitialPose::Request::SharedPtr startPose()
    {
        const auto amcl = ask(*amcl_, [this] {
            return amcl_->get_parameters(
                { "global_frame_id", "initial_pose.x", "initial_pose.y", "initial_pose.yaw" });
        });
        if (!amcl)
        {
            return nullptr;
        }

        auto  request             = std::make_shared<SetInitialPose::Request>();
        auto& pose                = request->pose;
        pose.header.frame_id      = amcl->at(0).as_string();
        pose.header.stamp         = now();
        pose.pose.pose.position.x = amcl->at(1).as_double();
        pose.pose.pose.position.y = amcl->at(2).as_double();
        pose.pose.pose.orientation =
            tf2::toMsg(tf2::Quaternion(tf2::Vector3(0.0, 0.0, 1.0), amcl->at(3).as_double()));
        // Row-major 6x6 over x, y, z, roll, pitch, yaw.
        pose.pose.covariance[0]  = position_std_m_ * position_std_m_;
        pose.pose.covariance[7]  = position_std_m_ * position_std_m_;
        pose.pose.covariance[35] = yaw_std_rad_ * yaw_std_rad_;
        return request;
    }

    double       position_std_m_;
    double       yaw_std_rad_;
    std::int64_t scans_;

    rclcpp::Client<GetState>::SharedPtr                        state_;
    rclcpp::Client<SetInitialPose>::SharedPtr                  set_pose_;
    rclcpp::Client<Empty>::SharedPtr                           update_;
    rclcpp::AsyncParametersClient::SharedPtr                   amcl_;
    PoseWithCovarianceStamped::ConstSharedPtr                  found_;
    rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr pose_sub_;
    rclcpp::executors::SingleThreadedExecutor                  executor_;
};

}  // namespace
}  // namespace g1_navigation

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try
    {
        std::make_shared<g1_navigation::StartPose>()->run();
    }
    catch (const rclcpp::exceptions::RCLError&)
    {
        // A request sent as the context shuts down is no fault.
        if (rclcpp::ok())
        {
            throw;
        }
    }
    rclcpp::shutdown();
    return 0;
}
