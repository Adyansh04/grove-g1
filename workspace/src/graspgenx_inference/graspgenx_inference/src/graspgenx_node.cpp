#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <format>
#include <graspgenx_inference_msgs/msg/grasp.hpp>
#include <graspgenx_inference_msgs/srv/propose_grasps.hpp>
#include <memory>
#include <random>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <stdexcept>
#include <string>
#include <tf2_eigen/tf2_eigen.hpp>
#include <vector>

#include "graspgenx_inference/grasp_planner.hpp"
#include "tensorrt_engine/served_model.hpp"

namespace graspgenx_inference
{
namespace
{

using Clock = std::chrono::steady_clock;

double millisecondsSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

struct Settings
{
    PlannerConfig                    planner;
    std::string                      service;
    tensorrt_engine::ServingSettings serving;
};

Settings readSettings(rclcpp::Node& node)
{
    rcl_interfaces::msg::ParameterDescriptor once;
    // Read at start: a later set would report success and change nothing.
    once.read_only  = true;
    const auto read = [&]<typename T>(const std::string& name, const T& value) {
        return node.declare_parameter<T>(name, value, once);
    };
    const auto size = [&](const std::string& name) {
        const auto values = read(name, std::vector<double>{});
        if (values.size() != 3)
        {
            throw std::invalid_argument(
                std::format("graspgenx_inference: {} needs three numbers, metres", name));
        }
        std::array<float, 3> out{};
        std::ranges::transform(values, out.begin(), [](double v) { return static_cast<float>(v); });
        return out;
    };
    Settings s;
    s.planner.model_dir           = read("model_dir", std::string("/root/data/models/graspgenx"));
    s.planner.gripper.open_size   = size("gripper.open_size");
    s.planner.gripper.open_centre = size("gripper.open_centre");
    s.planner.gripper.half_open_size   = size("gripper.half_open_size");
    s.planner.gripper.half_open_centre = size("gripper.half_open_centre");
    s.planner.gripper.fingertip_depth  = static_cast<float>(read("gripper.fingertip_depth_m", 0.0));
    const auto diffusion               = read("diffusion_grasps", std::int64_t{ 200 });
    const auto top_down                = read("top_down_grasps", std::int64_t{ 50 });
    const auto workspace               = read("engine_workspace_mb", std::int64_t{ 2048 });
    s.service                          = read("service", std::string("propose_grasps"));
    s.serving                          = tensorrt_engine::ServingSettings::declare(node);

    const auto positive = [](const std::array<float, 3>& v) {
        return std::ranges::all_of(v, [](float x) { return x > 0.0F; });
    };
    if (!positive(s.planner.gripper.open_size) || !positive(s.planner.gripper.half_open_size) ||
        s.planner.gripper.fingertip_depth <= 0.0F)
    {
        throw std::invalid_argument(
            "graspgenx_inference: the gripper's sizes and fingertip_depth_m must be positive");
    }
    // The scorer takes at most 4096.
    if (diffusion < 1 || top_down < 0 || diffusion + top_down > 4096)
    {
        throw std::invalid_argument(
            "graspgenx_inference: diffusion_grasps must be at least 1, top_down_grasps not "
            "negative, both together at most 4096");
    }
    if (workspace < 1)
    {
        throw std::invalid_argument("graspgenx_inference: engine_workspace_mb must be positive");
    }
    s.planner.diffusion_grasps = static_cast<int>(diffusion);
    s.planner.top_down_grasps  = static_cast<int>(top_down);
    s.planner.workspace_bytes  = static_cast<std::size_t>(workspace) << 20U;
    return s;
}

std::vector<Eigen::Vector3f> finitePoints(const sensor_msgs::msg::PointCloud2& cloud)
{
    std::vector<Eigen::Vector3f> points;
    points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
    for (sensor_msgs::PointCloud2ConstIterator<float> it(cloud, "x"); it != it.end(); ++it)
    {
        if (const Eigen::Vector3f p(it[0], it[1], it[2]); p.allFinite())
        {
            points.push_back(p);
        }
    }
    return points;
}

}  // namespace

/**
 * @class GraspGenXNode
 * @brief Serves GraspGenX's grasps for one object's points as the `propose_grasps` service.
 * @details The model loads at start (`preload`) or on the first request, and is freed after
 * `idle_unload_s` without one (0: never) where the GPU is shared. A failed load is answered with
 * its reason until `load_retry_s` has passed. After a CUDA error other than running out of memory
 * the process ends, once the request has its answer, for launch to start a clean one. All
 * parameters are read-only.
 */
class GraspGenXNode : public rclcpp::Node
{
public:
    using ProposeGrasps = graspgenx_inference_msgs::srv::ProposeGrasps;

    explicit GraspGenXNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("graspgenx", options)
      , settings_(readSettings(*this))
      , group_(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive))
      , planner_(
            *this, "GraspGenX",
            [this] { return std::make_unique<GraspPlanner>(settings_.planner); }, settings_.serving,
            group_)
      , service_(create_service<ProposeGrasps>(
            settings_.service,
            [this](
                const std::shared_ptr<ProposeGrasps::Request>&  req,
                const std::shared_ptr<ProposeGrasps::Response>& res) { onRequest(*req, *res); },
            rclcpp::ServicesQoS(), group_))
    {
        RCLCPP_INFO(
            get_logger(),
            "GraspGenX ready; model from %s",
            settings_.planner.model_dir.c_str());
    }

private:
    void onRequest(const ProposeGrasps::Request& req, ProposeGrasps::Response& res)
    {
        if (const auto why = planner_.answer([&] { propose(req, res); }))
        {
            res         = ProposeGrasps::Response{};
            res.message = *why;
        }
    }

    void propose(const ProposeGrasps::Request& req, ProposeGrasps::Response& res)
    {
        const std::vector<Eigen::Vector3f> points = finitePoints(req.object_cloud);
        if (points.size() < GraspPlanner::kMinPoints)
        {
            res.message = std::format(
                "{} points on the object, the model needs {}",
                points.size(),
                GraspPlanner::kMinPoints);
            return;
        }
        GraspPlanner&            planner = planner_.get();
        const std::uint64_t      seed    = req.seed != 0 ? req.seed : draw_();
        const auto               start   = Clock::now();
        std::vector<ScoredGrasp> grasps  = planner.propose(points, seed);
        const double             took_ms = millisecondsSince(start);
        const auto               below   = std::ranges::find_if(grasps, [&](const ScoredGrasp& g) {
            return g.score < req.min_score;
        });
        grasps.erase(below, grasps.end());
        if (req.max_grasps > 0 && grasps.size() > req.max_grasps)
        {
            grasps.resize(req.max_grasps);
        }
        if (grasps.empty())
        {
            res.message = std::format("no grasp scores {:.2f} or more", req.min_score);
            return;
        }
        res.header = req.object_cloud.header;
        res.grasps.reserve(grasps.size());
        for (const ScoredGrasp& grasp : grasps)
        {
            graspgenx_inference_msgs::msg::Grasp& out = res.grasps.emplace_back();
            out.pose                                  = tf2::toMsg(grasp.gripper.cast<double>());
            out.score                                 = grasp.score;
        }
        res.success = true;
        res.message =
            std::format("{} grasps in {:.1f} ms, drawn by seed {}", grasps.size(), took_ms, seed);
        RCLCPP_INFO(
            get_logger(),
            "%s on %zu points, the best at %.2f",
            res.message.c_str(),
            points.size(),
            static_cast<double>(grasps.front().score));
    }

    const Settings                   settings_;
    rclcpp::CallbackGroup::SharedPtr group_;
    // Used in group_, which runs one callback at a time.
    tensorrt_engine::ServedModel<GraspPlanner> planner_;
    std::mt19937_64                            draw_{ std::random_device{}() };
    rclcpp::Service<ProposeGrasps>::SharedPtr  service_;
};

}  // namespace graspgenx_inference

RCLCPP_COMPONENTS_REGISTER_NODE(graspgenx_inference::GraspGenXNode)
