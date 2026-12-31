/**
 * @file g1_dex3_system.cpp
 * @brief One Dex3-1 hand as a ros2_control system, over rt/dex3/<side>/{cmd,state}.
 */

#include "g1_hand_interface/g1_dex3_system.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <unitree/robot/channel/channel_factory.hpp>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace g1_hand_interface
{
namespace
{
/// Long enough for the hand's firmware to come up after the body component has claimed the wire.
constexpr auto kFirstStateTimeout = std::chrono::seconds(5);

/// @p text as a number, or nullopt, so a bad parameter cannot throw out of on_init.
std::optional<double> toDouble(const std::string& text)
{
    try
    {
        return std::stod(text);
    }
    catch (const std::exception&)
    {
        return std::nullopt;
    }
}

std::optional<int> toInt(const std::string& text)
{
    try
    {
        return std::stoi(text);
    }
    catch (const std::exception&)
    {
        return std::nullopt;
    }
}

/// Falls back on an absent, empty or unparseable value.
double paramOr(const hardware_interface::HardwareInfo& info, const std::string& key, double fallback)
{
    const auto it = info.hardware_parameters.find(key);
    return it == info.hardware_parameters.end() ? fallback :
                                                  toDouble(it->second).value_or(fallback);
}

/// Clears the flag on every exit from write().
struct InWriteGuard
{
    std::atomic<bool>* flag;
    ~InWriteGuard() { flag->store(false); }
};

std::string paramOr(
    const hardware_interface::HardwareInfo& info, const std::string& key,
    const std::string& fallback)
{
    const auto it = info.hardware_parameters.find(key);
    return it == info.hardware_parameters.end() || it->second.empty() ? fallback : it->second;
}
}  // namespace

hardware_interface::CallbackReturn
G1Dex3System::on_init(const hardware_interface::HardwareComponentInterfaceParams& params)
{
    if (SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }
    const auto& info = get_hardware_info();

    const auto side_it = info.hardware_parameters.find("side");
    if (side_it == info.hardware_parameters.end() ||
        (side_it->second != "left" && side_it->second != "right"))
    {
        RCLCPP_FATAL(
            logger_,
            "the 'side' parameter must be exactly \"left\" or \"right\"; it picks both "
            "the channel pair and the joint prefix");
        return hardware_interface::CallbackReturn::ERROR;
    }
    side_   = side_it->second;
    logger_ = rclcpp::get_logger("g1_dex3_" + side_ + "_system");

    if (info.joints.size() != kNumHandJoints)
    {
        RCLCPP_FATAL(
            logger_,
            "expected %zu joints for the %s hand but got %zu",
            kNumHandJoints,
            side_.c_str(),
            info.joints.size());
        return hardware_interface::CallbackReturn::ERROR;
    }

    // The wire is positional, so a URDF in any other order would close the wrong fingers.
    for (std::size_t i = 0; i < kNumHandJoints; ++i)
    {
        const std::string expected = side_ + "_hand_" + kJointSuffixes[i] + "_joint";
        if (info.joints[i].name != expected)
        {
            RCLCPP_FATAL(
                logger_,
                "joint %zu is '%s' but the Dex3 wire order needs '%s' there",
                i,
                info.joints[i].name.c_str(),
                expected.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        // Required, not defaulted, so a renamed param fails here instead of widening the range.
        const auto& limits = info.joints[i].parameters;
        if (!limits.contains("min") || !limits.contains("max"))
        {
            RCLCPP_FATAL(logger_, "joint '%s' needs min and max params", info.joints[i].name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        const std::optional<double> lower = toDouble(limits.at("min"));
        const std::optional<double> upper = toDouble(limits.at("max"));
        if (!lower || !upper)
        {
            RCLCPP_FATAL(
                logger_,
                "joint '%s' has a non-numeric min or max",
                info.joints[i].name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        lower_limit_[i] = *lower;
        upper_limit_[i] = *upper;
        // std::clamp is undefined for transposed bounds.
        if (!(lower_limit_[i] < upper_limit_[i]))
        {
            RCLCPP_FATAL(logger_, "joint '%s' has min >= max", info.joints[i].name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        // ros2_control creates only the interfaces the URDF declares, and this component
        // serves each of them.
        const auto declares = [](const auto& list, std::string_view name) {
            return std::any_of(list.begin(), list.end(), [&](const auto& iface) {
                return iface.name == name;
            });
        };
        const auto& joint = info.joints[i];
        if (!declares(joint.state_interfaces, hardware_interface::HW_IF_POSITION) ||
            !declares(joint.state_interfaces, hardware_interface::HW_IF_VELOCITY) ||
            !declares(joint.state_interfaces, hardware_interface::HW_IF_EFFORT) ||
            !declares(joint.command_interfaces, hardware_interface::HW_IF_POSITION))
        {
            RCLCPP_FATAL(
                logger_,
                "joint '%s' must declare position, velocity and effort states and a position "
                "command",
                joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    kp_                   = paramOr(info, "kp", 1.5);
    kd_                   = paramOr(info, "kd", 0.2);
    command_publish_rate_ = paramOr(info, "command_publish_rate", 100.0);
    max_joint_velocity_   = paramOr(info, "max_joint_velocity_rad_s", 3.0);
    state_timeout_s_      = paramOr(info, "state_timeout_ms", 200.0) / 1000.0;
    state_topic_          = paramOr(info, "state_topic", "rt/dex3/" + side_ + "/state");
    cmd_topic_            = "rt/dex3/" + side_ + "/cmd";

    // Keep empty: a non-empty interface makes the SDK discard CYCLONEDDS_URI, which pins loopback.
    network_interface_ = paramOr(info, "network_interface", std::string{});

    // Required: a wrong domain shows up only as a hand that never reports state.
    if (!info.hardware_parameters.contains("domain_id"))
    {
        RCLCPP_FATAL(logger_, "<hardware> needs a domain_id param");
        return hardware_interface::CallbackReturn::ERROR;
    }
    const std::optional<int> domain_id = toInt(info.hardware_parameters.at("domain_id"));
    if (!domain_id)
    {
        RCLCPP_FATAL(logger_, "domain_id must be an integer");
        return hardware_interface::CallbackReturn::ERROR;
    }
    domain_id_ = *domain_id;

    // kp 0 would be fingers that report as driven and hold nothing.
    if (command_publish_rate_ <= 0.0 || max_joint_velocity_ <= 0.0 || state_timeout_s_ <= 0.0 ||
        kp_ <= 0.0 || kd_ <= 0.0)
    {
        RCLCPP_FATAL(
            logger_,
            "kp, kd, command_publish_rate, max_joint_velocity_rad_s and state_timeout_ms must "
            "all be strictly positive");
        return hardware_interface::CallbackReturn::ERROR;
    }

    // motor_cmd is an unbounded sequence; unresized, DDS accepts it and nothing moves.
    hand_cmd_.motor_cmd().resize(kNumHandJoints);
    return hardware_interface::CallbackReturn::SUCCESS;
}

G1Dex3System::~G1Dex3System() { closeChannels(); }

bool G1Dex3System::initializeSdk()
{
    try
    {
        openChannels();
        // Refuse to drive fingers we cannot see: seeding from measured is what makes the first
        // command a no-op instead of a jump.
        first_state_received_ = false;
        const auto deadline   = std::chrono::steady_clock::now() + kFirstStateTimeout;
        while (!first_state_received_.load())
        {
            if (std::chrono::steady_clock::now() > deadline)
            {
                RCLCPP_ERROR(
                    logger_,
                    "no HandState on %s -- is the hand powered?",
                    state_topic_.c_str());
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return true;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(logger_, "SDK init failed: %s", e.what());
        return false;
    }
}

void G1Dex3System::openChannels()
{
    // A no-op if the body component or the other hand already initialised the factory.
    unitree::robot::ChannelFactory::Instance()->Init(domain_id_, network_interface_);
    if (!handstate_subscriber_)
    {
        auto subscriber =
            std::make_shared<unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::HandState_>>(
                state_topic_);
        subscriber->InitChannel([this](const void* message) { handStateCallback(message); }, 1);
        handstate_subscriber_ = std::move(subscriber);
    }
    if (!handcmd_publisher_)
    {
        auto publisher =
            std::make_shared<unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::HandCmd_>>(
                cmd_topic_);
        publisher->InitChannel();
        handcmd_publisher_ = std::move(publisher);
    }
}

void G1Dex3System::closeChannels()
{
    handstate_subscriber_.reset();
    handcmd_publisher_.reset();
}

void G1Dex3System::handStateCallback(const void* message)
{
    const auto& state = *static_cast<const unitree_hg::msg::dds_::HandState_*>(message);
    HandSample  sample;
    sample.motors = state.motor_state().size();
    for (std::size_t i = 0; i < std::min(sample.motors, kNumHandJoints); ++i)
    {
        const auto& motor  = state.motor_state()[i];
        sample.position[i] = motor.q();
        sample.velocity[i] = motor.dq();
        sample.effort[i]   = motor.tau_est();
    }
    sample.arrival = std::chrono::steady_clock::now();
    state_box_.set(sample);
    first_state_received_ = true;
}

hardware_interface::CallbackReturn G1Dex3System::on_activate(const rclcpp_lifecycle::State&)
{
    if (!initializeSdk())
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    const HandSample sample = state_box_.get();
    if (sample.motors < kNumHandJoints)
    {
        RCLCPP_ERROR(
            logger_,
            "HandState carried %zu motors, need %zu -- refusing to activate",
            sample.motors,
            kNumHandJoints);
        return hardware_interface::CallbackReturn::ERROR;
    }
    // Before read() may run: the last activation's sample would read as a hand gone stale.
    latest_state_    = sample;
    sdk_initialized_ = true;

    for (std::size_t i = 0; i < kNumHandJoints; ++i)
    {
        position_state_[i]   = sample.position[i];
        position_command_[i] = position_state_[i];
        ramped_command_[i]   = position_state_[i];
    }
    publishStates(true);
    publishCommands();
    seeded_       = true;
    last_publish_ = std::chrono::steady_clock::now();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn G1Dex3System::on_deactivate(const rclcpp_lifecycle::State&)
{
    release();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn G1Dex3System::on_error(const rclcpp_lifecycle::State&)
{
    release();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn G1Dex3System::on_shutdown(const rclcpp_lifecycle::State&)
{
    release();
    return hardware_interface::CallbackReturn::SUCCESS;
}

void G1Dex3System::release()
{
    // Cleared first so write() stops, then any write() already inside is waited out: the release
    // frame has to be the last.
    seeded_ = false;
    while (in_write_.load())
    {
        std::this_thread::yield();
    }
    publish(false);
    sdk_initialized_ = false;
}

std::vector<hardware_interface::StateInterface::ConstSharedPtr>
G1Dex3System::on_export_state_interfaces()
{
    auto interfaces = SystemInterface::on_export_state_interfaces();
    for (std::size_t i = 0; i < kNumHandJoints; ++i)
    {
        const std::string prefix = info_.joints[i].name + "/";
        position_state_if_[i] =
            get_state_interface_handle(prefix + hardware_interface::HW_IF_POSITION);
        velocity_state_if_[i] =
            get_state_interface_handle(prefix + hardware_interface::HW_IF_VELOCITY);
        effort_state_if_[i] = get_state_interface_handle(prefix + hardware_interface::HW_IF_EFFORT);
    }
    // The interfaces start at NaN; a broadcaster reading before the first read() gets these.
    publishStates(true);
    return interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
G1Dex3System::on_export_command_interfaces()
{
    auto interfaces = SystemInterface::on_export_command_interfaces();
    for (std::size_t i = 0; i < kNumHandJoints; ++i)
    {
        position_command_if_[i] = get_command_interface_handle(
            info_.joints[i].name + "/" + hardware_interface::HW_IF_POSITION);
    }
    publishCommands();
    return interfaces;
}

void G1Dex3System::publishStates(bool wait_until_set)
{
    for (std::size_t i = 0; i < kNumHandJoints; ++i)
    {
        (void)set_state(position_state_if_[i], position_state_[i], wait_until_set);
        (void)set_state(velocity_state_if_[i], velocity_state_[i], wait_until_set);
        (void)set_state(effort_state_if_[i], effort_state_[i], wait_until_set);
    }
}

void G1Dex3System::publishCommands()
{
    for (std::size_t i = 0; i < kNumHandJoints; ++i)
    {
        (void)set_command(position_command_if_[i], position_command_[i], true);
    }
}

hardware_interface::return_type G1Dex3System::read(const rclcpp::Time&, const rclcpp::Duration&)
{
    if (!sdk_initialized_.load())
    {
        return hardware_interface::return_type::OK;
    }

    // A busy box keeps the previous sample; the age check below catches one that stops coming.
    if (const std::optional<HandSample> latest = state_box_.try_get())
    {
        latest_state_ = *latest;
    }

    // Before the size check, so a stream that stops on a short frame still trips the timeout.
    const auto age = std::chrono::steady_clock::now() - latest_state_.arrival;
    if (seeded_ && age > std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                             std::chrono::duration<double>(state_timeout_s_)))
    {
        RCLCPP_ERROR(logger_, "%s went stale while active", state_topic_.c_str());
        return hardware_interface::return_type::ERROR;
    }

    if (latest_state_.motors < kNumHandJoints)
    {
        RCLCPP_WARN_THROTTLE(
            logger_,
            clock_,
            2000,
            "HandState carried %zu motors, need %zu -- holding the last reading",
            latest_state_.motors,
            kNumHandJoints);
        return hardware_interface::return_type::OK;
    }

    for (std::size_t i = 0; i < kNumHandJoints; ++i)
    {
        position_state_[i] = latest_state_.position[i];
        velocity_state_[i] = latest_state_.velocity[i];
        effort_state_[i]   = latest_state_.effort[i];
    }
    publishStates(false);
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type
G1Dex3System::write(const rclcpp::Time&, const rclcpp::Duration& period)
{
    // Raised before seeded_ is read, both sequentially consistent: either a release sees this and
    // waits, or this sees seeded_ cleared and stays out.
    in_write_.store(true);
    const InWriteGuard guard{ &in_write_ };
    if (!seeded_.load())
    {
        return hardware_interface::return_type::OK;
    }

    // The slew is the only limit on finger speed. period is clamped because a stalled loop would
    // widen the step and a negative one would transpose std::clamp's bounds.
    const double step = max_joint_velocity_ * std::clamp(period.seconds(), 0.0, 0.1);
    for (std::size_t i = 0; i < kNumHandJoints; ++i)
    {
        // A busy interface leaves the previous tick's target in place.
        (void)get_command(position_command_if_[i], position_command_[i], false);
        // Hold on a non-finite target: std::clamp passes NaN through and ramped_command_ would
        // never recover.
        if (!std::isfinite(position_command_[i]))
        {
            continue;
        }
        const double target = std::clamp(position_command_[i], lower_limit_[i], upper_limit_[i]);
        ramped_command_[i] += std::clamp(target - ramped_command_[i], -step, step);
    }

    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_publish_).count() < 1.0 / command_publish_rate_)
    {
        return hardware_interface::return_type::OK;
    }
    last_publish_ = now;
    publish(true);
    return hardware_interface::return_type::OK;
}

void G1Dex3System::publish(bool driven)
{
    if (!handcmd_publisher_)
    {
        return;
    }
    for (std::size_t i = 0; i < kNumHandJoints; ++i)
    {
        packHandMotor(
            hand_cmd_.motor_cmd()[i],
            i,
            driven,
            driven ? ramped_command_[i] : position_state_[i],
            kp_,
            kd_);
    }
    handcmd_publisher_->Write(hand_cmd_);
}

}  // namespace g1_hand_interface

PLUGINLIB_EXPORT_CLASS(g1_hand_interface::G1Dex3System, hardware_interface::SystemInterface)
