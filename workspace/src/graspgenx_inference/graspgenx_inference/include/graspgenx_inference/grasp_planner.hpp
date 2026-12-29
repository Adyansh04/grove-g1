#pragma once

#include <Eigen/Geometry>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <vector>

namespace graspgenx_inference
{

/**
 * @brief A gripper as GraspGenX knows it: the box its fingers sweep, open and half open.
 * @details In the frame of the gripper's base, metres: x is the direction the fingers close along,
 * z the approach.
 */
struct Gripper
{
    /// Extents of the box between the open fingers.
    std::array<float, 3> open_size{};
    /// Its centre.
    std::array<float, 3> open_centre{};
    /// Extents of the box with the fingers half closed.
    std::array<float, 3> half_open_size{};
    /// Its centre.
    std::array<float, 3> half_open_centre{};
    /// From the base to the fingertips along the approach.
    float fingertip_depth{ 0.0F };
};

/** @brief Where the model is, the gripper and how many grasps to make. */
struct PlannerConfig
{
    /// Holds `onnx/` and `weights/` from `export_graspgenx.py`. The engines built from them for
    /// this GPU go to `engines/` in it.
    std::filesystem::path model_dir;
    /// The gripper the grasps are for.
    Gripper gripper;
    /// Grasps the model samples by diffusion, at least 1.
    int diffusion_grasps{ 200 };
    /// Grasps proposed from above on the object's bounding box, which the model only scores.
    int top_down_grasps{ 50 };
    /// GPU memory TensorRT may use while it builds an engine, bytes.
    std::size_t workspace_bytes{ std::size_t{ 2 } << 30 };
};

/** @brief A grasp and the model's confidence in it. */
struct ScoredGrasp
{
    /// The gripper's base in the frame of the points.
    Eigen::Isometry3f gripper{ Eigen::Isometry3f::Identity() };
    /// 0 to 1.
    float score{ 0.0F };
};

/**
 * @class GraspPlanner
 * @brief GraspGenX's grasps for one object's points, on NVIDIA's C++ runtime and TensorRT.
 * @details Construction builds the engines that are missing (a minute or so, once per GPU), loads
 * them and captures the whole inference as one CUDA graph.
 *
 * @warning Not thread-safe: one call at a time.
 */
class GraspPlanner
{
public:
    /// Fewest points the model takes.
    static constexpr std::size_t kMinPoints = 100;

    /**
     * @brief Loads the model for a gripper.
     * @param config The model, the gripper and the numbers of grasps.
     * @throws tensorrt_engine::CudaFailure If there is no usable GPU, or it cannot hold the model.
     * @throws std::runtime_error If the model is missing or does not load.
     */
    explicit GraspPlanner(const PlannerConfig& config);
    ~GraspPlanner();
    GraspPlanner(const GraspPlanner&)            = delete;
    GraspPlanner& operator=(const GraspPlanner&) = delete;

    /**
     * @brief Proposes grasps for an object.
     * @param points The object's points, at least kMinPoints, in a frame with z up, metres. Of more
     * than 3500 the model sees 3500, evenly spaced in the given order.
     * @param seed Seed of the sampling: the same points and seed give the same grasps.
     * @return The grasps with a valid pose, best first.
     * @throws std::invalid_argument If there are too few points.
     * @throws tensorrt_engine::CudaFailure If the GPU fails.
     * @throws std::runtime_error If the object is wider than the model was exported for (about 3 m).
     */
    [[nodiscard]] std::vector<ScoredGrasp>
    propose(std::span<const Eigen::Vector3f> points, std::uint64_t seed);

    /** @return GPU memory the model holds, bytes. */
    [[nodiscard]] std::size_t gpuBytes() const;

private:
    // Keeps CUDA and TensorRT out of the users of this header.
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace graspgenx_inference
