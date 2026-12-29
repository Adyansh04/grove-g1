#include "graspgenx_inference/grasp_planner.hpp"

#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <driver_types.h>
#include <graspgenx/runtime.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "tensorrt_engine/cuda.hpp"
#include "tensorrt_engine/cuda_failure.hpp"
#include "tensorrt_engine/engine.hpp"

namespace graspgenx_inference
{
namespace
{

namespace fs = std::filesystem;
using tensorrt_engine::EngineSource;

constexpr std::size_t kEmbeddingSize = 512;

// A gripper's features for the model's two networks.
struct Embeddings
{
    std::array<float, kEmbeddingSize> generator{};
    std::array<float, kEmbeddingSize> discriminator{};
};

int totalGrasps(const PlannerConfig& config)
{
    return config.diffusion_grasps + config.top_down_grasps;
}

EngineSource gripperEncoder(const PlannerConfig& config)
{
    return { .onnx   = config.model_dir / "onnx" / "gripper_encoder.onnx",
             .engine = config.model_dir / "engines" / "gripper_encoder.plan" };
}

// The engines under the names NVIDIA's runtime looks for. It captures them into one CUDA graph
// whose streams it orders itself.
void ensureEngines(const PlannerConfig& config)
{
    const fs::path                    onnx    = config.model_dir / "onnx";
    const fs::path                    engines = config.model_dir / "engines";
    const std::array<EngineSource, 4> sources{
        EngineSource{ .onnx          = onnx / "ptv3_generator.onnx",
                      .engine        = engines / "ptv3" / "ptv3_generator_fp16.plan",
                      .extra_streams = 0 },
        EngineSource{ .onnx          = onnx / "ptv3_discriminator.onnx",
                      .engine        = engines / "ptv3" / "ptv3_discriminator_fp16.plan",
                      .extra_streams = 0 },
        EngineSource{ .onnx   = onnx / "denoiser.onnx",
                      .engine = engines /
                                std::format("denoiser_core_d{}_fp16.plan", config.diffusion_grasps),
                      .fixed         = { { "sample_embedding", config.diffusion_grasps } },
                      .extra_streams = 0 },
        EngineSource{ .onnx = onnx / "scorer.onnx",
                      .engine =
                          engines / std::format("scorer_core_c{}_fp32.plan", totalGrasps(config)),
                      .fixed         = { { "canonical_rt", totalGrasps(config) } },
                      .extra_streams = 0 }
    };
    for (const EngineSource& source : sources)
    {
        tensorrt_engine::ensureEngine(source, config.workspace_bytes);
    }
}

// The diffusion starts from the first rows of a Sobol sequence (six fp16 values each), which the
// runtime reads from a file per number of grasps. The start is the same whatever the length.
void ensureInitialSamples(const PlannerConfig& config)
{
    constexpr std::uintmax_t kRowBytes = 6 * 2;

    const fs::path weights = config.model_dir / "weights";
    const fs::path all     = weights / "sobol_initial_sample.bin";
    const fs::path start =
        weights / std::format("sobol_initial_sample_d{}.bin", config.diffusion_grasps);
    const std::uintmax_t bytes = static_cast<std::uintmax_t>(config.diffusion_grasps) * kRowBytes;
    if (fs::exists(start) && fs::file_size(start) == bytes &&
        fs::last_write_time(start) >= fs::last_write_time(all))
    {
        return;
    }
    if (fs::file_size(all) < bytes)
    {
        throw std::runtime_error(std::format(
            "{} starts at most {} diffusion grasps, {} are wanted",
            all.string(),
            fs::file_size(all) / kRowBytes,
            config.diffusion_grasps));
    }
    std::vector<char> rows(bytes);
    std::ifstream(all, std::ios::binary).read(rows.data(), static_cast<std::streamsize>(bytes));
    std::ofstream out(start, std::ios::binary);
    if (!out.write(rows.data(), static_cast<std::streamsize>(bytes)))
    {
        throw std::runtime_error(std::format("Cannot write {}", start.string()));
    }
}

graspgenx::RuntimeConfig prepare(const PlannerConfig& config)
{
    ensureEngines(config);
    ensureInitialSamples(config);
    graspgenx::RuntimeConfig out;
    out.artifact_directory = config.model_dir;
    out.gripper_depth      = config.gripper.fingertip_depth;
    out.diffusion_grasps   = config.diffusion_grasps;
    out.obb_grasps         = config.top_down_grasps;
    return out;
}

Embeddings encode(const PlannerConfig& config)
{
    // As the encoders were trained: the open box, then the half-open one, each size then centre.
    std::array<float, 12> sweep_volume{};
    auto*                 at = sweep_volume.begin();
    for (const auto& part : { config.gripper.open_size,
                              config.gripper.open_centre,
                              config.gripper.half_open_size,
                              config.gripper.half_open_centre })
    {
        at = std::ranges::copy(part, at).out;
    }
    const auto runtime = tensorrt_engine::owned(
        nvinfer1::createInferRuntime(tensorrt_engine::logger()),
        "createInferRuntime");
    const auto engine =
        tensorrt_engine::loadEngine(*runtime, gripperEncoder(config), config.workspace_bytes);
    const auto context =
        tensorrt_engine::owned(engine->createExecutionContext(), "createExecutionContext");
    const tensorrt_engine::CudaStream   stream;
    const tensorrt_engine::DeviceBuffer input(sizeof(sweep_volume), "the gripper");
    const tensorrt_engine::DeviceBuffer generator(sizeof(Embeddings::generator), "its features");
    const tensorrt_engine::DeviceBuffer discriminator(
        sizeof(Embeddings::discriminator),
        "its features");
    stream.copy(input.at(), sweep_volume.data(), input.bytes(), cudaMemcpyHostToDevice);
    if (!context->setTensorAddress("sweep_volume", input.at()) ||
        !context->setTensorAddress("generator_embedding", generator.at()) ||
        !context->setTensorAddress("discriminator_embedding", discriminator.at()) ||
        !context->enqueueV3(stream.get()))
    {
        throw std::runtime_error("The gripper encoder does not run: export the model again");
    }
    Embeddings out;
    stream.copy(out.generator.data(), generator.at(), generator.bytes(), cudaMemcpyDeviceToHost);
    stream.copy(
        out.discriminator.data(),
        discriminator.at(),
        discriminator.bytes(),
        cudaMemcpyDeviceToHost);
    stream.wait("gripper encoder");
    return out;
}

// From a handler: NVIDIA's runtime throws plain errors for CUDA's too, and one that lasts shows at
// the next call.
[[noreturn]] void rethrowAsCuda(const std::exception& error)
{
    if (cudaDeviceSynchronize() != cudaSuccess)
    {
        throw tensorrt_engine::CudaFailure(error.what(), false);
    }
    throw;
}

}  // namespace

class GraspPlanner::Impl
{
public:
    explicit Impl(const PlannerConfig& config)
      : runtime_(prepare(config))
      , count_(static_cast<std::size_t>(totalGrasps(config)))
      , poses_(count_ * sizeof(Pose), "the grasps (host)")
      , scores_(count_ * sizeof(float), "their scores (host)")
      , valid_(count_ * sizeof(std::uint8_t), "which are valid (host)")
    {
        const Embeddings gripper = encode(config);
        runtime_.SetGripperEmbeddings(gripper.generator.data(), gripper.discriminator.data());
    }

    std::vector<ScoredGrasp> propose(std::span<const Eigen::Vector3f> points, std::uint64_t seed)
    {
        static_assert(sizeof(Eigen::Vector3f) == 3 * sizeof(float));
        try
        {
            runtime_.InferHostAsync(
                points.front().data(),
                static_cast<std::int64_t>(points.size()),
                seed,
                0,
                stream_.get());
        }
        catch (const std::exception& e)
        {
            rethrowAsCuda(e);
        }
        const graspgenx::DeviceOutputs out = runtime_.outputs();
        std::array<bool, 4>            overflow{};
        stream_.copy(poses_.at(), out.grasps, poses_.bytes(), cudaMemcpyDeviceToHost);
        stream_.copy(scores_.at(), out.confidence, scores_.bytes(), cudaMemcpyDeviceToHost);
        stream_.copy(valid_.at(), out.valid, valid_.bytes(), cudaMemcpyDeviceToHost);
        stream_.copy(
            overflow.data(),
            out.ptv3_topology_overflow,
            sizeof(overflow),
            cudaMemcpyDeviceToHost);
        stream_.wait("GraspGenX");
        if (std::ranges::any_of(overflow, [](bool o) { return o; }))
        {
            throw std::runtime_error("The object is too wide for the model as it was exported");
        }
        return collect();
    }

    [[nodiscard]] std::size_t gpuBytes() const
    {
        const graspgenx::RuntimeMemory memory = runtime_.memory();
        return memory.persistent_cuda_bytes + memory.tensorrt_device_memory_bytes;
    }

private:
    using Pose = std::array<float, 16>;

    [[nodiscard]] std::vector<ScoredGrasp> collect() const
    {
        std::vector<ScoredGrasp> out;
        out.reserve(count_);
        for (std::size_t i = 0; i < count_; ++i)
        {
            // The valid ones come first, best first.
            if (valid_.as<std::uint8_t>()[i] == 0)
            {
                break;
            }
            ScoredGrasp& grasp     = out.emplace_back();
            grasp.score            = scores_.as<float>()[i];
            grasp.gripper.matrix() = Eigen::Map<const Eigen::Matrix<float, 4, 4, Eigen::RowMajor>>(
                poses_.as<Pose>()[i].data());
        }
        return out;
    }

    graspgenx::Runtime            runtime_;
    std::size_t                   count_;
    tensorrt_engine::PinnedBuffer poses_;
    tensorrt_engine::PinnedBuffer scores_;
    tensorrt_engine::PinnedBuffer valid_;
    // Last, so that it is gone first: its work ends before the buffers it uses do.
    tensorrt_engine::CudaStream stream_;
};

GraspPlanner::GraspPlanner(const PlannerConfig& config)
  : impl_(std::make_unique<Impl>(config))
{}

GraspPlanner::~GraspPlanner() = default;

std::vector<ScoredGrasp>
GraspPlanner::propose(std::span<const Eigen::Vector3f> points, std::uint64_t seed)
{
    if (points.size() < kMinPoints)
    {
        throw std::invalid_argument(
            std::format("{} points, the model takes at least {}", points.size(), kMinPoints));
    }
    return impl_->propose(points, seed);
}

std::size_t GraspPlanner::gpuBytes() const { return impl_->gpuBytes(); }

}  // namespace graspgenx_inference
