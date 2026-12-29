#include <ament_index_cpp/get_package_share_path.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cv_bridge/cv_bridge.hpp>
#include <exception>
#include <filesystem>
#include <format>
#include <memory>
#include <mutex>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sam3_inference_msgs/srv/segment_objects.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "sam3_inference/request_checks.hpp"
#include "sam3_inference/sam3_engine.hpp"
#include "tensorrt_engine/cuda_failure.hpp"
#include "tensorrt_engine/lazy_model.hpp"

namespace sam3_inference
{
namespace
{

// The preload runs once, right after the executor starts spinning.
constexpr std::chrono::milliseconds kPreloadDelay{ 100 };

using Clock = std::chrono::steady_clock;

Clock::duration seconds(double s)
{
    return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
}

struct Settings
{
    EngineConfig engine;
    float        min_score;
    double       max_image_age_s;
    double       idle_unload_s;
    double       idle_check_s;
    double       load_retry_s;
    bool         preload;
    std::string  image_topic;
    std::string  service;
};

Settings readSettings(rclcpp::Node& node)
{
    const auto read = [&node]<typename T>(const std::string& name, const T& value) {
        rcl_interfaces::msg::ParameterDescriptor once;
        // Read at start: a later set would report success and change nothing.
        once.read_only = true;
        return node.declare_parameter<T>(name, value, once);
    };
    Settings s;
    s.engine.model_dir    = read("model_dir", std::string("/root/data/models/sam3"));
    s.engine.engine_dir   = read("engine_dir", std::string("/root/data/models/sam3/engines"));
    s.engine.precision    = read("precision", std::string("fp16"));
    const auto  workspace = read("engine_workspace_mb", std::int64_t{ 2048 });
    const auto  cached    = read("max_cached_prompts", std::int64_t{ 64 });
    const auto  at_once   = read("phrases_at_once", std::int64_t{ 4 });
    std::string words     = read("vocabulary", std::string());
    if (words.empty())
    {
        words = (ament_index_cpp::get_package_share_path("sam3_inference") / "resources" /
                 "bpe_simple_vocab_16e6.txt.gz")
                    .string();
    }
    s.engine.vocabulary_path = words;
    s.min_score              = static_cast<float>(read("min_score", 0.5));
    s.max_image_age_s        = read("max_image_age_s", 1.0);
    s.idle_unload_s          = read("idle_unload_s", 0.0);
    s.idle_check_s           = read("idle_check_s", 5.0);
    s.load_retry_s           = read("load_retry_s", 60.0);
    s.preload                = read("preload", true);
    s.image_topic            = read("image_topic", std::string());
    s.service                = read("service", std::string("segment_objects"));
    if (workspace < 1 || cached < 1 || at_once < 1 || s.max_image_age_s <= 0.0 ||
        s.idle_check_s <= 0.0 || s.idle_unload_s < 0.0 || s.load_retry_s < 0.0)
    {
        throw std::invalid_argument(
            "sam3_segmentation: engine_workspace_mb, max_cached_prompts, phrases_at_once, "
            "max_image_age_s and idle_check_s must be positive, idle_unload_s and load_retry_s "
            "not negative");
    }
    s.engine.workspace_bytes    = static_cast<std::size_t>(workspace) << 20U;
    s.engine.max_cached_prompts = static_cast<std::size_t>(cached);
    s.engine.phrases_at_once    = static_cast<std::size_t>(at_once);
    return s;
}

}  // namespace

/**
 * @class Sam3SegmentationNode
 * @brief Serves SAM 3.1 open-vocabulary instance segmentation as the `segment_objects` service.
 * @details A request segments the image it carries, or, when `image_topic` is set, the newest image
 * of that topic, for each of its prompts. The engines load at start (`preload`) or on the first
 * request, and are freed after `idle_unload_s` without one (0: never) where the GPU is shared. A
 * failed load is answered with its reason until `load_retry_s` has passed. All parameters are
 * read-only.
 */
class Sam3SegmentationNode : public rclcpp::Node
{
public:
    using SegmentObjects = sam3_inference_msgs::srv::SegmentObjects;

    explicit Sam3SegmentationNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("sam3_segmentation", options)
      , settings_(readSettings(*this))
      , engine_([this] { return loadEngine(); }, seconds(settings_.load_retry_s))
      , service_group_(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive))
    {
        if (!settings_.image_topic.empty())
        {
            image_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            rclcpp::SubscriptionOptions sub;
            sub.callback_group = image_group_;
            image_sub_         = create_subscription<sensor_msgs::msg::Image>(
                settings_.image_topic,
                rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
                    const std::scoped_lock lock(image_mutex_);
                    latest_ = std::move(msg);
                },
                sub);
        }
        service_ = create_service<SegmentObjects>(
            settings_.service,
            [this](
                const std::shared_ptr<SegmentObjects::Request>&  req,
                const std::shared_ptr<SegmentObjects::Response>& res) { onSegment(req, *res); },
            rclcpp::ServicesQoS(),
            service_group_);
        if (settings_.idle_unload_s > 0.0)
        {
            idle_timer_ = create_wall_timer(
                std::chrono::duration<double>(settings_.idle_check_s),
                [this] {
                    if (engine_.freeIfIdle(seconds(settings_.idle_unload_s)))
                    {
                        RCLCPP_INFO(
                            get_logger(),
                            "SAM 3.1 idle for %.0f s: engines freed",
                            settings_.idle_unload_s);
                    }
                },
                service_group_);
        }
        if (settings_.preload)
        {
            preload_timer_ = create_wall_timer(
                kPreloadDelay,
                [this] {
                    preload_timer_->cancel();
                    preload();
                },
                service_group_);
        }
        RCLCPP_INFO(
            get_logger(),
            "SAM 3.1 segmentation ready; engines from %s",
            settings_.engine.engine_dir.c_str());
    }

private:
    [[nodiscard]] std::unique_ptr<Sam3Engine> loadEngine()
    {
        const auto start  = Clock::now();
        auto       engine = std::make_unique<Sam3Engine>(settings_.engine);
        RCLCPP_INFO(
            get_logger(),
            "SAM 3.1 engines loaded in %.1f s",
            std::chrono::duration<double>(Clock::now() - start).count());
        return engine;
    }

    void preload()
    {
        try
        {
            static_cast<void>(engine_.get());
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(get_logger(), "SAM 3.1 engines did not load: %s", e.what());
        }
    }

    void
    onSegment(const std::shared_ptr<SegmentObjects::Request>& req, SegmentObjects::Response& res)
    {
        res.success = false;
        try
        {
            serve(req, res);
        }
        catch (const tensorrt_engine::CudaFailure& e)
        {
            res.success = false;
            res.message = std::format("SAM 3.1 failed: {}", e.what());
            RCLCPP_ERROR(get_logger(), "%s", res.message.c_str());
            // The error stays for this process's life: launch's respawn starts a clean one, a
            // second from now, once this request has its answer.
            if (!e.outOfMemory())
            {
                exit_timer_ =
                    create_wall_timer(std::chrono::seconds(1), [] { std::_Exit(EXIT_FAILURE); });
            }
        }
        catch (const std::exception& e)
        {
            res.success = false;
            res.message = std::format("SAM 3.1 failed: {}", e.what());
            RCLCPP_ERROR(get_logger(), "%s", res.message.c_str());
        }
    }

    void serve(const std::shared_ptr<SegmentObjects::Request>& req, SegmentObjects::Response& res)
    {
        if (const auto why = checkPrompts(req->prompts))
        {
            res.message = *why;
            return;
        }
        // The request's own image, shared with the request instead of copied.
        sensor_msgs::msg::Image::ConstSharedPtr image;
        if (!req->image.data.empty())
        {
            image = sensor_msgs::msg::Image::ConstSharedPtr(req, &req->image);
        }
        else if (!image_sub_)
        {
            res.message = "no image in the request, and no image_topic is configured";
            return;
        }
        else
        {
            {
                const std::scoped_lock lock(image_mutex_);
                image = latest_;
            }
            if (!image)
            {
                res.message = std::format(
                    "no image in the request and none received on {}",
                    image_sub_->get_topic_name());
                return;
            }
            const auto age_s =
                imageAgeS(image->header.stamp.sec, image->header.stamp.nanosec, now().seconds());
            if (!age_s || *age_s > settings_.max_image_age_s)
            {
                res.message = std::format(
                    "the newest image is older than {:.1f} s or has a negative stamp",
                    settings_.max_image_age_s);
                return;
            }
        }
        cv_bridge::CvImageConstPtr rgb;
        try
        {
            rgb = cv_bridge::toCvShare(image, "rgb8");
        }
        catch (const cv_bridge::Exception& e)
        {
            res.message = std::format("cannot read the image: {}", e.what());
            return;
        }
        const float min_score = req->min_score > 0.0F ? req->min_score : settings_.min_score;
        Sam3Engine& engine    = engine_.get();
        const std::vector<Instance> instances = engine.segment(rgb->image, req->prompts, min_score);
        res.header                            = image->header;
        res.segments.reserve(instances.size());
        for (const Instance& instance : instances)
        {
            sam3_inference_msgs::msg::Segment& segment = res.segments.emplace_back();
            segment.label                              = instance.label;
            segment.score                              = instance.score;
            segment.roi.x_offset                       = static_cast<std::uint32_t>(instance.box.x);
            segment.roi.y_offset                       = static_cast<std::uint32_t>(instance.box.y);
            segment.roi.width  = static_cast<std::uint32_t>(instance.box.width);
            segment.roi.height = static_cast<std::uint32_t>(instance.box.height);
            cv_bridge::CvImage(image->header, "mono8", instance.mask).toImageMsg(segment.mask);
        }
        const Timing& t = engine.timing();
        RCLCPP_INFO(
            get_logger(),
            "%zu instances of %zu prompts: preprocess %.1f, image %.1f, text %.1f, detector %.1f, "
            "masks %.1f, post %.1f ms",
            instances.size(),
            req->prompts.size(),
            t.preprocess_ms,
            t.image_encoder_ms,
            t.text_encoder_ms,
            t.detector_ms,
            t.mask_decoder_ms,
            t.postprocess_ms);
        res.success = true;
        res.message = std::format("{} instances", instances.size());
    }

    const Settings settings_;
    // Used in service_group_, which runs one callback at a time.
    tensorrt_engine::LazyModel<Sam3Engine>                   engine_;
    rclcpp::CallbackGroup::SharedPtr                         service_group_;
    rclcpp::CallbackGroup::SharedPtr                         image_group_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Service<SegmentObjects>::SharedPtr               service_;
    rclcpp::TimerBase::SharedPtr                             idle_timer_;
    rclcpp::TimerBase::SharedPtr                             preload_timer_;
    rclcpp::TimerBase::SharedPtr                             exit_timer_;
    // Guards latest_, written by the image callback and read by the service.
    std::mutex                              image_mutex_;
    sensor_msgs::msg::Image::ConstSharedPtr latest_;
};

}  // namespace sam3_inference

RCLCPP_COMPONENTS_REGISTER_NODE(sam3_inference::Sam3SegmentationNode)
