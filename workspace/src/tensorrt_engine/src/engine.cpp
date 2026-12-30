#include "tensorrt_engine/engine.hpp"

#include <NvInfer.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "tensorrt_engine/cuda.hpp"

namespace tensorrt_engine
{
namespace
{

namespace fs = std::filesystem;

class Logger : public nvinfer1::ILogger
{
public:
    void log(Severity severity, const char* message) noexcept override
    {
        if (severity <= Severity::kWARNING)
        {
            std::cerr << "[TensorRT] " << message << '\n';
        }
    }
};

std::vector<char> readFile(const fs::path& path)
{
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in)
    {
        throw std::runtime_error(std::format("Cannot open {}", path.string()));
    }
    std::vector<char> data(static_cast<std::size_t>(in.tellg()));
    in.seekg(0);
    in.read(data.data(), static_cast<std::streamsize>(data.size()));
    return data;
}

// What an engine is built from and for.
std::string stampOf(const EngineSource& source)
{
    cudaDeviceProp gpu{};
    checkCuda(cudaGetDeviceProperties(&gpu, 0), "cudaGetDeviceProperties");
    std::string stamp = std::format(
        "{} bytes, written {}, {}, TensorRT {}",
        fs::file_size(source.onnx),
        fs::last_write_time(source.onnx).time_since_epoch().count(),
        static_cast<const char*>(gpu.name),
        getInferLibVersion());
    for (const auto& [input, size] : source.fixed)
    {
        stamp += std::format(", {} of {}", size, input);
    }
    if (source.max_batch > 1)
    {
        stamp += std::format(", batches up to {}", source.max_batch);
    }
    return stamp;
}

fs::path stampPath(const fs::path& engine) { return engine.string() + ".source"; }

std::string readStamp(const fs::path& engine)
{
    std::ifstream in(stampPath(engine));
    std::string   stamp;
    std::getline(in, stamp);
    return stamp;
}

// Reads the graph into the network. The parser owns the weights the network points at, so it must
// live until the engine is built.
std::unique_ptr<nvonnxparser::IParser>
parse(const fs::path& onnx, nvinfer1::INetworkDefinition& network)
{
    auto parser = owned(nvonnxparser::createParser(network, logger()), "createParser");
    if (!parser->parseFromFile(onnx.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING)))
    {
        std::string errors;
        for (int i = 0; i < parser->getNbErrors(); ++i)
        {
            errors += std::format("\n  {}", parser->getError(i)->desc());
        }
        throw std::runtime_error(std::format("Cannot parse {}{}", onnx.string(), errors));
    }
    return parser;
}

void fixSizes(nvinfer1::INetworkDefinition& network, const EngineSource& source)
{
    std::map<std::string, std::int64_t> left = source.fixed;
    for (int i = 0; i < network.getNbInputs(); ++i)
    {
        nvinfer1::ITensor& input = *network.getInput(i);
        if (const auto it = left.find(input.getName()); it != left.end())
        {
            nvinfer1::Dims dims = input.getDimensions();
            dims.d[0]           = it->second;
            input.setDimensions(dims);
            left.erase(it);
        }
    }
    if (!left.empty())
    {
        throw std::runtime_error(
            std::format("{} has no input {}", source.onnx.string(), left.begin()->first));
    }
}

// Declares the sizes the first axis may have where it is still open.
void openBatches(
    nvinfer1::IBuilder& builder, nvinfer1::IBuilderConfig& config,
    const nvinfer1::INetworkDefinition& network, std::int64_t max_batch)
{
    using Select = nvinfer1::OptProfileSelector;

    nvinfer1::IOptimizationProfile* profile = nullptr;
    for (int i = 0; i < network.getNbInputs(); ++i)
    {
        const nvinfer1::ITensor& input = *network.getInput(i);
        nvinfer1::Dims           dims  = input.getDimensions();
        if (dims.nbDims == 0 || dims.d[0] != -1)
        {
            continue;
        }
        if (profile == nullptr)
        {
            profile = builder.createOptimizationProfile();
        }
        const auto declare = [&](Select select, std::int64_t size) {
            dims.d[0] = size;
            return profile != nullptr && profile->setDimensions(input.getName(), select, dims);
        };
        if (!declare(Select::kMIN, 1) || !declare(Select::kOPT, max_batch) ||
            !declare(Select::kMAX, max_batch))
        {
            throw std::runtime_error(
                std::format("TensorRT refused batches of {} for {}", max_batch, input.getName()));
        }
    }
    if (profile != nullptr && config.addOptimizationProfile(profile) < 0)
    {
        throw std::runtime_error("TensorRT refused the batch sizes");
    }
}

// Written beside its final name and renamed: an interrupted write never looks built.
void writeEngine(const fs::path& path, const nvinfer1::IHostMemory& engine)
{
    fs::create_directories(path.parent_path());
    const fs::path partial = path.string() + ".tmp";
    {
        std::ofstream out(partial, std::ios::binary);
        out.write(
            static_cast<const char*>(engine.data()),
            static_cast<std::streamsize>(engine.size()));
        out.close();
        if (!out)
        {
            std::error_code ignored;
            fs::remove(partial, ignored);
            throw std::runtime_error(std::format("Cannot write {}", path.string()));
        }
    }
    fs::rename(partial, path);
}

void buildEngine(const EngineSource& source, std::size_t workspace_bytes)
{
    std::cerr << std::format("[tensorrt_engine] building {}\n", source.engine.string());
    const auto builder = owned(nvinfer1::createInferBuilder(logger()), "createInferBuilder");
#if NV_TENSORRT_MAJOR < 11
    // TensorRT 10 (JetPack 6) builds a weakly typed network unless told, and would recast the
    // graph's layers as it saw fit; 11 keeps the types the graph has.
    constexpr std::uint32_t kNetworkFlags =
        1U << static_cast<std::uint32_t>(nvinfer1::NetworkDefinitionCreationFlag::kSTRONGLY_TYPED);
#else
    constexpr std::uint32_t kNetworkFlags = 0;
#endif
    const auto network = owned(builder->createNetworkV2(kNetworkFlags), "createNetworkV2");
    const auto parser  = parse(source.onnx, *network);
    const auto config  = owned(builder->createBuilderConfig(), "createBuilderConfig");
    config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, workspace_bytes);
    if (source.extra_streams)
    {
        config->setMaxAuxStreams(*source.extra_streams);
    }
    fixSizes(*network, source);
    openBatches(*builder, *config, *network, source.max_batch);
    const std::unique_ptr<nvinfer1::IHostMemory> engine(
        builder->buildSerializedNetwork(*network, *config));
    if (!engine)
    {
        throw std::runtime_error(std::format("TensorRT could not build {}", source.onnx.string()));
    }
    writeEngine(source.engine, *engine);
    // Without it the next start builds again, which is slow but correct.
    std::ofstream(stampPath(source.engine)) << stampOf(source) << '\n';
}

}  // namespace

nvinfer1::ILogger& logger()
{
    static Logger instance;
    return instance;
}

void ensureEngine(const EngineSource& source, std::size_t workspace_bytes)
{
    const bool have_engine = fs::exists(source.engine);
    if (!fs::exists(source.onnx))
    {
        if (!have_engine)
        {
            throw std::runtime_error(std::format(
                "Neither {} nor {} exists",
                source.engine.string(),
                source.onnx.string()));
        }
        return;
    }
    if (!have_engine || readStamp(source.engine) != stampOf(source))
    {
        buildEngine(source, workspace_bytes);
    }
}

std::unique_ptr<nvinfer1::ICudaEngine>
loadEngine(nvinfer1::IRuntime& runtime, const EngineSource& source, std::size_t workspace_bytes)
{
    ensureEngine(source, workspace_bytes);
    const auto load = [&] {
        const std::vector<char> data = readFile(source.engine);
        return std::unique_ptr<nvinfer1::ICudaEngine>(
            runtime.deserializeCudaEngine(data.data(), data.size()));
    };
    std::unique_ptr<nvinfer1::ICudaEngine> engine = load();
    if (!engine)
    {
        checkCuda(cudaDeviceSynchronize(), std::format("loading {}", source.engine.string()));
        if (!fs::exists(source.onnx))
        {
            throw std::runtime_error(std::format(
                "Cannot load {}: built for another GPU or TensorRT? {} is not there to build it "
                "again",
                source.engine.string(),
                source.onnx.string()));
        }
        // Its stamp fits its graph, so the file is damaged.
        buildEngine(source, workspace_bytes);
        engine = load();
    }
    if (!engine)
    {
        throw std::runtime_error(
            std::format("Cannot load {}, though just built", source.engine.string()));
    }
    return engine;
}

}  // namespace tensorrt_engine
