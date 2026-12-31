#pragma once

#include <chrono>
#include <cstdlib>
#include <exception>
#include <format>
#include <functional>
#include <memory>
#include <optional>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>
#include <utility>

#include "tensorrt_engine/cuda_failure.hpp"
#include "tensorrt_engine/lazy_model.hpp"

namespace tensorrt_engine
{

/** @brief When a node loads its model, and when it lets go of it. */
struct ServingSettings
{
    /** @brief How long without a request frees the model, seconds; 0 for never. */
    double idle_unload_s{ 0.0 };
    /** @brief How often that is looked at, seconds. */
    double idle_check_s{ 5.0 };
    /** @brief How long a failed load is answered with its reason, seconds. */
    double load_retry_s{ 60.0 };
    /** @brief Whether the model loads at the node's start instead of on the first request. */
    bool preload{ true };

    /**
     * @brief Reads the read-only parameters `idle_unload_s`, `idle_check_s`, `load_retry_s` and
     * `preload`.
     * @param node Whose parameters.
     * @throws std::invalid_argument If `idle_check_s` is not positive or another is negative.
     */
    static ServingSettings declare(rclcpp::Node& node)
    {
        rcl_interfaces::msg::ParameterDescriptor once;
        // Read at start: a later set would report success and change nothing.
        once.read_only = true;
        ServingSettings s;
        s.idle_unload_s = node.declare_parameter<double>("idle_unload_s", s.idle_unload_s, once);
        s.idle_check_s  = node.declare_parameter<double>("idle_check_s", s.idle_check_s, once);
        s.load_retry_s  = node.declare_parameter<double>("load_retry_s", s.load_retry_s, once);
        s.preload       = node.declare_parameter<bool>("preload", s.preload, once);
        if (s.idle_check_s <= 0.0 || s.idle_unload_s < 0.0 || s.load_retry_s < 0.0)
        {
            throw std::invalid_argument(
                "idle_check_s must be positive, idle_unload_s and load_retry_s not negative");
        }
        return s;
    }
};

/**
 * @class ServedModel
 * @brief A node's model: loaded at its start or when first asked for, and freed while nobody asks.
 * @details After a CUDA error other than running out of memory the process ends, a second later so
 * that the request has its answer: the error stays for the process's life, and launch's respawn
 * starts a clean one.
 *
 * @warning Not thread-safe: used only from callbacks of the group it was given.
 * @tparam Model What is served.
 */
template <typename Model>
class ServedModel
{
public:
    /**
     * @brief Loads nothing yet.
     * @param node Whose timers and logger it uses; outlives this.
     * @param name The model's name in the log and in answers.
     * @param load Makes the model, or throws.
     * @param settings When it loads and is freed.
     * @param group The mutually exclusive callback group its requests run in.
     * @param end What ends the process.
     */
    ServedModel(
        rclcpp::Node& node, std::string name, std::function<std::unique_ptr<Model>()> load,
        const ServingSettings& settings, rclcpp::CallbackGroup::SharedPtr group,
        std::function<void()> end = [] { std::_Exit(EXIT_FAILURE); })
      : node_(node)
      , name_(std::move(name))
      , model_(
            [this, load = std::move(load)] {
                const auto start  = Clock::now();
                auto       loaded = load();
                RCLCPP_INFO(
                    node_.get_logger(),
                    "%s loaded in %.1f s",
                    name_.c_str(),
                    std::chrono::duration<double>(Clock::now() - start).count());
                return loaded;
            },
            seconds(settings.load_retry_s))
      , group_(std::move(group))
      , end_(std::move(end))
    {
        if (settings.idle_unload_s > 0.0)
        {
            const double idle_s = settings.idle_unload_s;
            idle_timer_         = node_.create_wall_timer(
                std::chrono::duration<double>(settings.idle_check_s),
                [this, idle_s] {
                    if (model_.freeIfIdle(seconds(idle_s)))
                    {
                        RCLCPP_INFO(
                            node_.get_logger(),
                            "%s idle for %.0f s: freed",
                            name_.c_str(),
                            idle_s);
                    }
                },
                group_);
        }
        if (settings.preload)
        {
            // Right after the executor starts spinning.
            preload_timer_ = node_.create_wall_timer(
                std::chrono::milliseconds(100),
                [this] {
                    preload_timer_->cancel();
                    preload();
                },
                group_);
        }
    }

    ServedModel(const ServedModel&)            = delete;
    ServedModel& operator=(const ServedModel&) = delete;
    ServedModel(ServedModel&&)                 = delete;
    ServedModel& operator=(ServedModel&&)      = delete;
    ~ServedModel()                             = default;

    /**
     * @brief The model, loaded now if it is not; for use in answer().
     * @throws std::exception Why it does not load.
     */
    [[nodiscard]] Model& get() { return model_.get(); }

    /**
     * @brief Runs a request, and ends the process after a CUDA error that stays.
     * @param request What answers it, or throws.
     * @return Why it failed, in words for the answer and logged; nothing when it did not.
     */
    template <typename Request>
    [[nodiscard]] std::optional<std::string> answer(const Request& request)
    {
        try
        {
            request();
            return std::nullopt;
        }
        catch (const CudaFailure& e)
        {
            // One timer: a client that keeps asking would put the end off with each request.
            if (!e.outOfMemory() && !end_timer_)
            {
                end_timer_ =
                    node_.create_wall_timer(std::chrono::seconds(1), [this] { end_(); }, group_);
            }
            return failed(e);
        }
        catch (const std::exception& e)
        {
            return failed(e);
        }
    }

private:
    using Clock = std::chrono::steady_clock;

    static Clock::duration seconds(double s)
    {
        return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
    }

    void preload()
    {
        try
        {
            static_cast<void>(model_.get());
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(node_.get_logger(), "%s did not load: %s", name_.c_str(), e.what());
        }
    }

    std::string failed(const std::exception& error)
    {
        std::string why = std::format("{} failed: {}", name_, error.what());
        RCLCPP_ERROR(node_.get_logger(), "%s", why.c_str());
        return why;
    }

    rclcpp::Node&                    node_;
    std::string                      name_;
    LazyModel<Model>                 model_;
    rclcpp::CallbackGroup::SharedPtr group_;
    std::function<void()>            end_;
    rclcpp::TimerBase::SharedPtr     idle_timer_;
    rclcpp::TimerBase::SharedPtr     preload_timer_;
    rclcpp::TimerBase::SharedPtr     end_timer_;
};

}  // namespace tensorrt_engine
