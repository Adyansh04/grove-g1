#pragma once

#include <NvInfer.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace tensorrt_engine
{

/** @brief An engine file and the ONNX graph it is built from. */
struct EngineSource
{
    /// The graph, with its external weight files beside it if it has any.
    std::filesystem::path onnx;
    /// The engine built from it. `<engine>.source` beside it records what it was built from and for.
    std::filesystem::path engine;
    /// Inputs whose first axis the graph leaves open and the build fixes, with its size.
    std::map<std::string, std::int64_t> fixed{};
    /// Largest first axis of the inputs that stay open: the engine takes any from 1 to this.
    std::int64_t max_batch{ 1 };
    /// Streams the engine may use beside the caller's; TensorRT's choice when absent. 0 for an
    /// engine that is captured into a CUDA graph with others.
    std::optional<int> extra_streams{};
};

/** @brief TensorRT's messages on standard error, warnings and worse. */
[[nodiscard]] nvinfer1::ILogger& logger();

/**
 * @brief Takes ownership of what a TensorRT factory returned.
 * @details The factories return null on failure, for a missing GPU too.
 * @tparam T The TensorRT interface.
 * @param created What the factory returned.
 * @param call The factory, for the message.
 * @return The object.
 * @throws std::runtime_error If it is null.
 */
template <typename T>
[[nodiscard]] std::unique_ptr<T> owned(T* created, std::string_view call)
{
    if (created == nullptr)
    {
        throw std::runtime_error(
            std::format("{} failed: no usable GPU, or a driver too old for this CUDA?", call));
    }
    return std::unique_ptr<T>(created);
}

/**
 * @brief Builds an engine unless the one on disk is of this graph, sizes, GPU and TensorRT.
 * @details Takes from seconds to minutes. An engine whose graph is not there is taken as it is.
 * @param source The graph and the engine.
 * @param workspace_bytes GPU memory the build may use.
 * @throws CudaFailure If there is no usable GPU.
 * @throws std::runtime_error If neither file exists, or the graph does not build.
 */
void ensureEngine(const EngineSource& source, std::size_t workspace_bytes);

/**
 * @brief Loads an engine, building it first if needed.
 * @param runtime The TensorRT runtime that will own it.
 * @param source The graph and the engine.
 * @param workspace_bytes GPU memory a build may use.
 * @return The engine.
 * @throws CudaFailure If there is no usable GPU.
 * @throws std::runtime_error If it does not build or does not load.
 */
[[nodiscard]] std::unique_ptr<nvinfer1::ICudaEngine>
loadEngine(nvinfer1::IRuntime& runtime, const EngineSource& source, std::size_t workspace_bytes);

}  // namespace tensorrt_engine
