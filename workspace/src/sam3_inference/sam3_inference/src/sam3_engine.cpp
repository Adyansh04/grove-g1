#include "sam3_inference/sam3_engine.hpp"

#include <NvInfer.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>
#include <driver_types.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <iostream>
#include <map>
#include <memory>
#include <opencv2/imgproc.hpp>
#include <ratio>
#include <source_location>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "sam3_inference/clip_tokenizer.hpp"
#include "sam3_inference/cut_out.hpp"
#include "sam3_inference/tensor_types.hpp"

namespace sam3_inference
{
namespace
{

constexpr int         kInputSizePx   = 1008;
constexpr std::size_t kContextLength = 32;

using Clock = std::chrono::steady_clock;

double millisecondsSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

class Logger : public nvinfer1::ILogger
{
public:
    void log(Severity severity, const char* message) noexcept override
    {
        if (severity <= Severity::kWARNING)
        {
            std::cerr << std::format("[TensorRT] {}\n", message);
        }
    }
};

// Throws for a failed CUDA call, naming the call and where it was made.
void check(
    cudaError_t status, std::string_view what,
    std::source_location where = std::source_location::current())
{
    if (status != cudaSuccess)
    {
        throw CudaFailure(
            std::format(
                "{} ({}:{}): {}",
                what,
                std::filesystem::path(where.file_name()).filename().string(),
                where.line(),
                cudaGetErrorString(status)),
            status == cudaErrorMemoryAllocation);
    }
}

// TensorRT's factories return null on failure, for a missing GPU too.
template <typename T>
T* nonNull(T* created, std::string_view call)
{
    if (created == nullptr)
    {
        throw std::runtime_error(
            std::format("{} failed: no usable GPU, or a driver too old for this CUDA?", call));
    }
    return created;
}

ElementType elementType(nvinfer1::DataType type, const std::string& tensor)
{
    switch (type)
    {
        case nvinfer1::DataType::kFLOAT:
            return ElementType::kFloat32;
        case nvinfer1::DataType::kHALF:
            return ElementType::kFloat16;
        case nvinfer1::DataType::kBF16:
            return ElementType::kBfloat16;
        case nvinfer1::DataType::kINT32:
            return ElementType::kInt32;
        case nvinfer1::DataType::kINT64:
            return ElementType::kInt64;
        case nvinfer1::DataType::kINT8:
            return ElementType::kInt8;
        case nvinfer1::DataType::kUINT8:
            return ElementType::kUint8;
        case nvinfer1::DataType::kBOOL:
            return ElementType::kBool;
        default:
            throw std::runtime_error(std::format(
                "Tensor {} has the unsupported TensorRT type {}",
                tensor,
                static_cast<int>(type)));
    }
}

class DeviceBuffer
{
public:
    DeviceBuffer() = default;
    DeviceBuffer(std::size_t bytes, std::string_view label)
      : bytes_(bytes)
    {
        check(cudaMalloc(&ptr_, bytes), std::format("cudaMalloc of {} ({} bytes)", label, bytes));
    }
    DeviceBuffer(DeviceBuffer&& other) noexcept
      : ptr_(std::exchange(other.ptr_, nullptr))
      , bytes_(std::exchange(other.bytes_, 0))
    {}
    DeviceBuffer& operator=(DeviceBuffer&& other) noexcept
    {
        std::swap(ptr_, other.ptr_);
        std::swap(bytes_, other.bytes_);
        return *this;
    }
    DeviceBuffer(const DeviceBuffer&)            = delete;
    DeviceBuffer& operator=(const DeviceBuffer&) = delete;
    ~DeviceBuffer()
    {
        if (ptr_ != nullptr && cudaFree(ptr_) != cudaSuccess)
        {
            std::cerr << "[sam3] cudaFree failed\n";
        }
    }
    [[nodiscard]] void*       get() const noexcept { return ptr_; }
    [[nodiscard]] std::size_t bytes() const noexcept { return bytes_; }

private:
    void*       ptr_{ nullptr };
    std::size_t bytes_{ 0 };
};

// Page-locked host memory, so copies to and from the GPU run asynchronously.
class PinnedBuffer
{
public:
    PinnedBuffer() = default;
    PinnedBuffer(std::size_t bytes, std::string_view label)
      : bytes_(bytes)
    {
        check(
            cudaMallocHost(&ptr_, bytes),
            std::format("cudaMallocHost of {} ({} bytes)", label, bytes));
    }
    PinnedBuffer(PinnedBuffer&& other) noexcept
      : ptr_(std::exchange(other.ptr_, nullptr))
      , bytes_(std::exchange(other.bytes_, 0))
    {}
    PinnedBuffer& operator=(PinnedBuffer&& other) noexcept
    {
        std::swap(ptr_, other.ptr_);
        std::swap(bytes_, other.bytes_);
        return *this;
    }
    PinnedBuffer(const PinnedBuffer&)            = delete;
    PinnedBuffer& operator=(const PinnedBuffer&) = delete;
    ~PinnedBuffer()
    {
        if (ptr_ != nullptr && cudaFreeHost(ptr_) != cudaSuccess)
        {
            std::cerr << "[sam3] cudaFreeHost failed\n";
        }
    }
    [[nodiscard]] void*       get() const noexcept { return ptr_; }
    [[nodiscard]] std::size_t bytes() const noexcept { return bytes_; }

private:
    void*       ptr_{ nullptr };
    std::size_t bytes_{ 0 };
};

class CudaStream
{
public:
    CudaStream() { check(cudaStreamCreate(&stream_), "cudaStreamCreate"); }
    CudaStream(const CudaStream&)            = delete;
    CudaStream& operator=(const CudaStream&) = delete;
    CudaStream(CudaStream&&)                 = delete;
    CudaStream& operator=(CudaStream&&)      = delete;
    ~CudaStream()
    {
        if (stream_ != nullptr && cudaStreamDestroy(stream_) != cudaSuccess)
        {
            std::cerr << "[sam3] cudaStreamDestroy failed\n";
        }
    }
    [[nodiscard]] cudaStream_t get() const noexcept { return stream_; }

private:
    cudaStream_t stream_{ nullptr };
};

// A point in the stream the host waits for while later work is already queued.
class CudaEvent
{
public:
    CudaEvent() { check(cudaEventCreate(&event_), "cudaEventCreate"); }
    CudaEvent(const CudaEvent&)            = delete;
    CudaEvent& operator=(const CudaEvent&) = delete;
    CudaEvent(CudaEvent&&)                 = delete;
    CudaEvent& operator=(CudaEvent&&)      = delete;
    ~CudaEvent()
    {
        if (event_ != nullptr && cudaEventDestroy(event_) != cudaSuccess)
        {
            std::cerr << "[sam3] cudaEventDestroy failed\n";
        }
    }
    void record(const CudaStream& stream) const
    {
        check(cudaEventRecord(event_, stream.get()), "cudaEventRecord");
    }
    void wait(std::string_view what) const { check(cudaEventSynchronize(event_), what); }

private:
    cudaEvent_t event_{ nullptr };
};

std::vector<char> readFile(const std::filesystem::path& path)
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

// What an engine is built from: its graph's size and time, the TensorRT version and, for a graph
// that takes a batch, the largest one.
std::string sourceStamp(const std::filesystem::path& onnx, std::size_t max_batch)
{
    return std::format(
        "{} bytes, written {}, TensorRT {}{}",
        std::filesystem::file_size(onnx),
        std::filesystem::last_write_time(onnx).time_since_epoch().count(),
        getInferLibVersion(),
        max_batch > 1 ? std::format(", batches up to {}", max_batch) : "");
}

std::filesystem::path sourcePath(const std::filesystem::path& engine_path)
{
    return engine_path.string() + ".source";
}

std::string readSource(const std::filesystem::path& engine_path)
{
    std::ifstream in(sourcePath(engine_path));
    std::string   stamp;
    std::getline(in, stamp);
    return stamp;
}

// Declares the sizes, 1 to max_batch, of the first axis where the graph leaves it open.
void openBatches(
    nvinfer1::IBuilder& builder, nvinfer1::IBuilderConfig& build_config,
    const nvinfer1::INetworkDefinition& network, std::size_t max_batch)
{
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
            profile = nonNull(builder.createOptimizationProfile(), "createOptimizationProfile");
        }
        bool set  = true;
        dims.d[0] = 1;
        set &= profile->setDimensions(input.getName(), nvinfer1::OptProfileSelector::kMIN, dims);
        dims.d[0] = static_cast<std::int64_t>(max_batch);
        set &= profile->setDimensions(input.getName(), nvinfer1::OptProfileSelector::kOPT, dims);
        set &= profile->setDimensions(input.getName(), nvinfer1::OptProfileSelector::kMAX, dims);
        if (!set)
        {
            throw std::runtime_error(
                std::format("TensorRT refused batches of {} for {}", max_batch, input.getName()));
        }
    }
    if (profile != nullptr && build_config.addOptimizationProfile(profile) < 0)
    {
        throw std::runtime_error("TensorRT refused the batch sizes");
    }
}

void buildEngine(
    Logger& logger, const EngineConfig& config, const std::filesystem::path& onnx,
    const std::filesystem::path& engine_path, std::size_t max_batch)
{
    std::cerr << std::format(
        "[sam3] building {} from {} (minutes, once per GPU)\n",
        engine_path.filename().string(),
        onnx.string());
    const std::unique_ptr<nvinfer1::IBuilder> builder(
        nonNull(nvinfer1::createInferBuilder(logger), "createInferBuilder"));
#if NV_TENSORRT_MAJOR < 11
    // TensorRT 10 (JetPack 6) builds a weakly typed network unless told, and would recast the
    // graphs' layers as it saw fit; 11 keeps the types the graph has.
    constexpr std::uint32_t kNetworkFlags =
        1U << static_cast<std::uint32_t>(nvinfer1::NetworkDefinitionCreationFlag::kSTRONGLY_TYPED);
#else
    constexpr std::uint32_t kNetworkFlags = 0;
#endif
    const std::unique_ptr<nvinfer1::INetworkDefinition> network(
        nonNull(builder->createNetworkV2(kNetworkFlags), "createNetworkV2"));
    const std::unique_ptr<nvonnxparser::IParser> parser(
        nonNull(nvonnxparser::createParser(*network, logger), "createParser"));
    if (!parser->parseFromFile(onnx.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING)))
    {
        std::string errors;
        for (int i = 0; i < parser->getNbErrors(); ++i)
        {
            errors += std::format("\n  {}", parser->getError(i)->desc());
        }
        throw std::runtime_error(std::format("Cannot parse {}{}", onnx.string(), errors));
    }
    const std::unique_ptr<nvinfer1::IBuilderConfig> build_config(
        nonNull(builder->createBuilderConfig(), "createBuilderConfig"));
    build_config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, config.workspace_bytes);
    openBatches(*builder, *build_config, *network, max_batch);
    const std::unique_ptr<nvinfer1::IHostMemory> serialized(
        builder->buildSerializedNetwork(*network, *build_config));
    if (!serialized)
    {
        throw std::runtime_error(std::format("TensorRT could not build {}", onnx.string()));
    }
    std::filesystem::create_directories(engine_path.parent_path());
    // Written beside its final name and renamed: an interrupted write never looks built.
    const std::filesystem::path partial = engine_path.string() + ".tmp";
    {
        std::ofstream out(partial, std::ios::binary);
        out.write(
            static_cast<const char*>(serialized->data()),
            static_cast<std::streamsize>(serialized->size()));
        out.close();
        if (!out)
        {
            std::error_code ignored;
            std::filesystem::remove(partial, ignored);
            throw std::runtime_error(std::format("Cannot write {}", engine_path.string()));
        }
    }
    std::filesystem::rename(partial, engine_path);
    // Without it the next start builds again, which is slow but correct.
    std::ofstream(sourcePath(engine_path)) << sourceStamp(onnx, max_batch) << '\n';
}

// One engine with its context and the buffers it owns, by tensor name. A tensor's first axis is a
// batch where the graph leaves it open; buffers are sized for the largest one.
struct Graph
{
    std::string                                  name;
    std::unique_ptr<nvinfer1::ICudaEngine>       engine;
    std::unique_ptr<nvinfer1::IExecutionContext> context;
    std::map<std::string, DeviceBuffer>          owned;
    std::vector<std::string>                     batched_inputs;
    std::size_t                                  max_batch{ 1 };

    // Reads from the engine which inputs take a batch, and the largest one it was built for.
    void findBatch()
    {
        for (const std::string& tensor : names())
        {
            if (engine->getTensorIOMode(tensor.c_str()) == nvinfer1::TensorIOMode::kINPUT &&
                engine->getTensorShape(tensor.c_str()).d[0] == -1)
            {
                batched_inputs.push_back(tensor);
                max_batch = static_cast<std::size_t>(
                    engine->getProfileShape(tensor.c_str(), 0, nvinfer1::OptProfileSelector::kMAX)
                        .d[0]);
            }
        }
    }

    void setBatch(std::size_t size) const
    {
        for (const std::string& tensor : batched_inputs)
        {
            nvinfer1::Dims dims = engine->getTensorShape(tensor.c_str());
            dims.d[0]           = static_cast<std::int64_t>(size);
            if (!context->setInputShape(tensor.c_str(), dims))
            {
                throw std::runtime_error(std::format("{} does not take a batch of {}", name, size));
            }
        }
    }

    [[nodiscard]] bool has(const std::string& tensor) const
    {
        const std::vector<std::string> all = names();
        return std::ranges::find(all, tensor) != all.end();
    }

    // Elements of one entry along the first axis.
    [[nodiscard]] std::size_t entryCount(const std::string& tensor) const
    {
        const nvinfer1::Dims dims = engine->getTensorShape(tensor.c_str());
        std::size_t          n    = 1;
        for (int i = 1; i < dims.nbDims; ++i)
        {
            n *= static_cast<std::size_t>(std::max<std::int64_t>(dims.d[i], 1));
        }
        return n;
    }

    // Entries along the first axis: the largest batch where it is one.
    [[nodiscard]] std::size_t entries(const std::string& tensor) const
    {
        const nvinfer1::Dims dims = engine->getTensorShape(tensor.c_str());
        return dims.d[0] == -1 ? max_batch : static_cast<std::size_t>(dims.d[0]);
    }

    [[nodiscard]] ElementType type(const std::string& tensor) const
    {
        return elementType(engine->getTensorDataType(tensor.c_str()), tensor);
    }

    [[nodiscard]] std::size_t entryBytes(const std::string& tensor) const
    {
        return entryCount(tensor) * elementSize(type(tensor));
    }

    [[nodiscard]] std::size_t bytes(const std::string& tensor) const
    {
        return entries(tensor) * entryBytes(tensor);
    }

    [[nodiscard]] std::vector<std::string> names() const
    {
        std::vector<std::string> out;
        out.reserve(static_cast<std::size_t>(engine->getNbIOTensors()));
        for (int i = 0; i < engine->getNbIOTensors(); ++i)
        {
            out.emplace_back(engine->getIOTensorName(i));
        }
        return out;
    }

    // Allocates the tensors not listed in `shared` and binds them.
    void allocate(const std::vector<std::string>& shared)
    {
        for (const std::string& tensor : names())
        {
            if (std::ranges::find(shared, tensor) != shared.end())
            {
                continue;
            }
            DeviceBuffer buffer(bytes(tensor), name + "/" + tensor);
            bind(tensor, buffer.get());
            owned.emplace(tensor, std::move(buffer));
        }
    }

    void bind(const std::string& tensor, void* address) const
    {
        if (!context->setTensorAddress(tensor.c_str(), address))
        {
            throw std::runtime_error(std::format("Cannot bind tensor {}/{}", name, tensor));
        }
    }

    // Address of an owned tensor's entry along its first axis.
    [[nodiscard]] std::byte* at(const std::string& tensor, std::size_t entry = 0) const
    {
        const auto it = owned.find(tensor);
        if (it == owned.end())
        {
            throw std::runtime_error(std::format("No buffer for tensor {}/{}", name, tensor));
        }
        return static_cast<std::byte*>(it->second.get()) + (entry * entryBytes(tensor));
    }

    void run(cudaStream_t stream) const
    {
        if (!context->enqueueV3(stream))
        {
            throw std::runtime_error(std::format("TensorRT enqueue of {} failed", name));
        }
    }
};

std::unique_ptr<nvinfer1::ICudaEngine>
deserialize(nvinfer1::IRuntime& runtime, const std::filesystem::path& engine_path)
{
    const std::vector<char> data = readFile(engine_path);
    return std::unique_ptr<nvinfer1::ICudaEngine>(
        runtime.deserializeCudaEngine(data.data(), data.size()));
}

Graph loadGraph(
    nvinfer1::IRuntime& runtime, Logger& logger, const EngineConfig& config,
    const std::string& name, std::size_t max_batch = 1)
{
    const std::string           file        = name + "." + config.precision;
    const std::filesystem::path engine_path = config.engine_dir / (file + ".engine");
    const std::filesystem::path onnx        = config.model_dir / (file + ".onnx");
    std::error_code             ignored;
    std::filesystem::remove(engine_path.string() + ".tmp", ignored);  // an interrupted build
    const bool have_onnx   = std::filesystem::exists(onnx);
    const bool have_engine = std::filesystem::exists(engine_path);
    if (!have_engine && !have_onnx)
    {
        throw std::runtime_error(
            std::format("Neither {} nor {} exists", engine_path.string(), onnx.string()));
    }
    bool built = false;
    if (have_onnx)
    {
        if (!have_engine || readSource(engine_path) != sourceStamp(onnx, max_batch))
        {
            buildEngine(logger, config, onnx, engine_path, max_batch);
            built = true;
        }
    }
    Graph graph;
    graph.name   = name;
    graph.engine = deserialize(runtime, engine_path);
    if (!graph.engine && have_onnx && !built)
    {
        // Built for another GPU or TensorRT: the graph is here, so build it for this one.
        buildEngine(logger, config, onnx, engine_path, max_batch);
        graph.engine = deserialize(runtime, engine_path);
    }
    if (!graph.engine)
    {
        throw std::runtime_error(std::format(
            "Cannot load {}: built for another GPU or TensorRT? Delete it to rebuild from ONNX",
            engine_path.string()));
    }
    // The graphs run one after another, so they share one block of activation memory.
    graph.context.reset(graph.engine->createExecutionContext(
        nvinfer1::ExecutionContextAllocationStrategy::kUSER_MANAGED));
    if (!graph.context)
    {
        throw std::runtime_error(
            std::format("No execution context for {} (GPU memory?)", engine_path.string()));
    }
    graph.findBatch();
    return graph;
}

void expectTensor(const Graph& graph, const std::string& tensor, ElementType type, std::size_t count)
{
    if (!graph.has(tensor) || graph.type(tensor) != type || graph.entryCount(tensor) != count)
    {
        throw std::runtime_error(std::format(
            "{}/{} is not the tensor the engine expects ({} elements of the exported type): "
            "export all graphs again in one run",
            graph.name,
            tensor,
            count));
    }
}

// A tensor one graph writes and the next reads must agree in type and in the size of an entry.
void expectSame(const Graph& producer, const Graph& consumer, const std::string& tensor)
{
    if (!producer.has(tensor) || !consumer.has(tensor) ||
        producer.type(tensor) != consumer.type(tensor) ||
        producer.entryCount(tensor) != consumer.entryCount(tensor))
    {
        throw std::runtime_error(std::format(
            "{} differs between {} and {}: export all graphs again in one run",
            tensor,
            producer.name,
            consumer.name));
    }
}

// The tensors the graphs hand on, by who writes and who reads them.
constexpr std::array<const char*, 2> kImageForDetector{ "image_tokens", "geometry_token" };
constexpr std::array<const char*, 2> kImageForMasks{ "mask_level1", "mask_level0" };
constexpr std::array<const char*, 2> kText{ "language_mask", "language_features" };
constexpr std::array<const char*, 2> kDetectorForMasks{ "pixel_features", "mask_embeds" };

}  // namespace

struct Sam3Engine::Impl
{
    // An instance whose mask is on its way to `host_masks`.
    struct Find
    {
        std::size_t phrase;
        float       score;
    };

    Logger                              logger;
    std::unique_ptr<nvinfer1::IRuntime> runtime;
    Graph                               image;
    Graph                               text;
    Graph                               detector;
    Graph                               mask_decoder;
    ClipTokenizer                       tokenizer;
    CudaStream                          stream;
    CudaEvent                           scores_ready;
    CudaEvent                           masks_ready;
    DeviceBuffer                        activation;
    PinnedBuffer                        host_image;
    PinnedBuffer                        host_scores;
    PinnedBuffer                        host_masks;
    // Text features of the phrases asked for last, one slot each in a buffer per tensor of kText.
    std::array<DeviceBuffer, kText.size()> text_cache;
    std::map<std::string, std::size_t>     text_slots;
    std::size_t                            max_cached_prompts;
    std::size_t                            queries{ 0 };
    int                                    mask_side{ 0 };
    std::vector<Find>                      finds;
    Timing                                 timing;

    explicit Impl(const EngineConfig& config)
      : tokenizer(config.vocabulary_path)
      , max_cached_prompts(std::max<std::size_t>(1, config.max_cached_prompts))
    {
        int devices = 0;
        check(cudaGetDeviceCount(&devices), "cudaGetDeviceCount");
        if (devices == 0)
        {
            throw std::runtime_error("No CUDA device");
        }
        runtime.reset(nonNull(nvinfer1::createInferRuntime(logger), "createInferRuntime"));
        image    = loadGraph(*runtime, logger, config, "sam3_image_encoder");
        text     = loadGraph(*runtime, logger, config, "sam3_text_encoder");
        detector = loadGraph(
            *runtime,
            logger,
            config,
            "sam3_detector",
            std::max<std::size_t>(1, config.phrases_at_once));
        mask_decoder = loadGraph(*runtime, logger, config, "sam3_mask_decoder");
        checkTensors();
        shareActivationMemory();

        image.allocate({});
        text.allocate({});
        detector.allocate({ kImageForDetector.begin(), kImageForDetector.end() });
        std::vector<std::string> read{ kImageForMasks.begin(), kImageForMasks.end() };
        read.insert(read.end(), kDetectorForMasks.begin(), kDetectorForMasks.end());
        mask_decoder.allocate(read);
        for (const char* tensor : kImageForDetector)
        {
            detector.bind(tensor, image.at(tensor));
        }
        for (const char* tensor : kImageForMasks)
        {
            mask_decoder.bind(tensor, image.at(tensor));
        }
        for (std::size_t i = 0; i < kText.size(); ++i)
        {
            text_cache[i] = DeviceBuffer(max_cached_prompts * text.entryBytes(kText[i]), kText[i]);
        }

        const nvinfer1::Dims masks = mask_decoder.engine->getTensorShape("mask_logits");
        queries                    = static_cast<std::size_t>(masks.d[1]);
        mask_side                  = static_cast<int>(masks.d[2]);
        host_image                 = PinnedBuffer(image.bytes("image"), "image/image (host)");
        host_scores = PinnedBuffer(detector.bytes("scores"), "detector/scores (host)");
        host_masks  = PinnedBuffer(
            detector.max_batch * mask_decoder.bytes("mask_logits"),
            "mask_decoder/mask_logits (host)");
        finds.reserve(detector.max_batch * queries);
    }

    // The engines must be the graphs of one export: the buffers are sized from them.
    void checkTensors() const
    {
        expectTensor(
            image,
            "image",
            ElementType::kUint8,
            std::size_t{ 3 } * kInputSizePx * kInputSizePx);
        expectTensor(text, "tokens", ElementType::kInt64, kContextLength);
        for (const char* tensor : kImageForDetector)
        {
            expectSame(image, detector, tensor);
        }
        for (const char* tensor : kImageForMasks)
        {
            expectSame(image, mask_decoder, tensor);
        }
        for (const char* tensor : kText)
        {
            expectSame(text, detector, tensor);
        }
        for (const char* tensor : kDetectorForMasks)
        {
            expectSame(detector, mask_decoder, tensor);
        }
        // What the host reads.
        const std::size_t best = detector.has("scores") ? detector.entryCount("scores") : 0;
        expectTensor(detector, "scores", ElementType::kFloat32, best);
        const std::size_t pixels =
            mask_decoder.has("mask_logits") ? mask_decoder.entryCount("mask_logits") : 0;
        expectTensor(mask_decoder, "mask_logits", ElementType::kFloat32, pixels);
    }

    void shareActivationMemory()
    {
        const std::array<const Graph*, 4> graphs{ &image, &text, &detector, &mask_decoder };
        std::int64_t                      largest = 0;
        std::string                       sizes;
        for (const Graph* g : graphs)
        {
            const std::int64_t bytes = g->engine->getDeviceMemorySizeV2();
            largest                  = std::max(largest, bytes);
            sizes += std::format(" {} {:.0f} MiB", g->name, static_cast<double>(bytes) / 1048576.0);
        }
        activation = DeviceBuffer(static_cast<std::size_t>(largest), "activation memory");
        for (const Graph* g : graphs)
        {
            g->context->setDeviceMemoryV2(activation.get(), g->engine->getDeviceMemorySizeV2());
        }
        std::cerr
            << std::format("[sam3] activation memory:{}, shared block of the largest\n", sizes);
    }

    // Stretched to the model's size, as SAM 3's processor does; the graph scales the colours.
    void encodeImage(const cv::Mat& rgb)
    {
        auto    start = Clock::now();
        cv::Mat staged(kInputSizePx, kInputSizePx, CV_8UC3, host_image.get());
        cv::resize(rgb, staged, staged.size(), 0.0, 0.0, cv::INTER_LINEAR);
        copy(image.at("image"), host_image.get(), host_image.bytes(), cudaMemcpyHostToDevice);
        timing.preprocess_ms = millisecondsSince(start);
        start                = Clock::now();
        image.run(stream.get());
        check(cudaStreamSynchronize(stream.get()), "image encoder");
        timing.image_encoder_ms = millisecondsSince(start);
    }

    // The cache slot of a phrase's text features, computed on first use.
    std::size_t textSlot(const std::string& phrase)
    {
        if (const auto it = text_slots.find(phrase); it != text_slots.end())
        {
            return it->second;
        }
        const auto start = Clock::now();
        if (text_slots.size() >= max_cached_prompts)
        {
            // Copies out of the old slots are already queued ahead of what overwrites them.
            text_slots.clear();
        }
        const std::size_t               slot   = text_slots.size();
        const std::vector<std::int64_t> tokens = tokenizer.encode(phrase, kContextLength);
        copy(
            text.at("tokens"),
            tokens.data(),
            tokens.size() * sizeof(std::int64_t),
            cudaMemcpyHostToDevice);
        text.run(stream.get());
        for (std::size_t i = 0; i < kText.size(); ++i)
        {
            const std::size_t bytes = text.entryBytes(kText[i]);
            copy(
                static_cast<std::byte*>(text_cache[i].get()) + (slot * bytes),
                text.at(kText[i]),
                bytes,
                cudaMemcpyDeviceToDevice);
        }
        check(cudaStreamSynchronize(stream.get()), "text encoder");
        text_slots.emplace(phrase, slot);
        timing.text_encoder_ms += millisecondsSince(start);
        return slot;
    }

    // Queues the detector for a batch of phrases, and the copy of its scores.
    void queueDetector(std::span<const std::string> phrases)
    {
        for (std::size_t p = 0; p < phrases.size(); ++p)
        {
            const std::size_t slot = textSlot(phrases[p]);
            for (std::size_t i = 0; i < kText.size(); ++i)
            {
                const std::size_t bytes = text.entryBytes(kText[i]);
                copy(
                    detector.at(kText[i], p),
                    static_cast<const std::byte*>(text_cache[i].get()) + (slot * bytes),
                    bytes,
                    cudaMemcpyDeviceToDevice);
            }
        }
        detector.setBatch(phrases.size());
        detector.run(stream.get());
        copy(
            host_scores.get(),
            detector.at("scores"),
            phrases.size() * detector.entryBytes("scores"),
            cudaMemcpyDeviceToHost);
        scores_ready.record(stream);
    }

    // Waits for the scores of a batch and queues the masks of what scored enough, into `finds`.
    void queueMasks(std::size_t phrases, float min_score)
    {
        auto start = Clock::now();
        scores_ready.wait("detector");
        timing.detector_ms += millisecondsSince(start);

        start = Clock::now();
        const std::span<const float> scores(
            static_cast<const float*>(host_scores.get()),
            phrases * queries);
        finds.clear();
        for (std::size_t p = 0; p < phrases; ++p)
        {
            const std::size_t first = finds.size();
            // The queries come best first.
            for (const float score : scores.subspan(p * queries, queries))
            {
                if (score < min_score)
                {
                    break;
                }
                finds.push_back({ .phrase = p, .score = score });
            }
            const std::size_t count = finds.size() - first;
            if (count == 0)
            {
                continue;
            }
            for (const char* tensor : kDetectorForMasks)
            {
                mask_decoder.bind(tensor, detector.at(tensor, p));
            }
            mask_decoder.run(stream.get());
            copy(
                hostMask(first).data,
                mask_decoder.at("mask_logits"),
                count * mask_decoder.bytes("mask_logits") / queries,
                cudaMemcpyDeviceToHost);
        }
        masks_ready.record(stream);
        timing.mask_decoder_ms += millisecondsSince(start);
    }

    // Waits for the queued masks and cuts the instances out of them.
    void collectMasks(
        std::span<const std::string> phrases, cv::Size image_size, std::vector<Instance>& instances)
    {
        auto start = Clock::now();
        masks_ready.wait("mask decoder");
        timing.mask_decoder_ms += millisecondsSince(start);

        start = Clock::now();
        for (std::size_t i = 0; i < finds.size(); ++i)
        {
            CutOut cut = cutOut(hostMask(i), image_size);
            if (!cut.box.empty())
            {
                instances.push_back(
                    { phrases[finds[i].phrase], finds[i].score, cut.box, std::move(cut.mask) });
            }
        }
        timing.postprocess_ms += millisecondsSince(start);
    }

    // The logits of the i-th find's mask, in the host buffer the GPU copies them to.
    [[nodiscard]] cv::Mat hostMask(std::size_t i) const
    {
        const auto pixels =
            static_cast<std::size_t>(mask_side) * static_cast<std::size_t>(mask_side);
        return { mask_side,
                 mask_side,
                 CV_32F,
                 static_cast<float*>(host_masks.get()) + (i * pixels) };
    }

    void copy(
        void* to, const void* from, std::size_t bytes, cudaMemcpyKind kind,
        std::source_location where = std::source_location::current()) const
    {
        check(cudaMemcpyAsync(to, from, bytes, kind, stream.get()), "cudaMemcpyAsync", where);
    }
};

Sam3Engine::Sam3Engine(const EngineConfig& config)
  : impl_(std::make_unique<Impl>(config))
{}

Sam3Engine::~Sam3Engine() = default;

const Timing& Sam3Engine::timing() const noexcept { return impl_->timing; }

std::vector<Instance>
Sam3Engine::segment(const cv::Mat& rgb, std::span<const std::string> prompts, float min_score)
{
    if (rgb.empty() || rgb.type() != CV_8UC3)
    {
        throw std::invalid_argument("SAM 3 needs a non-empty CV_8UC3 RGB image");
    }
    Impl& m  = *impl_;
    m.timing = {};
    std::vector<Instance> instances;
    if (prompts.empty())
    {
        return instances;
    }
    m.encodeImage(rgb);
    std::span<const std::string> batch;
    const auto                   takeBatch = [&] {
        batch   = prompts.first(std::min(prompts.size(), m.detector.max_batch));
        prompts = prompts.subspan(batch.size());
    };
    takeBatch();
    m.queueDetector(batch);
    while (!batch.empty())
    {
        m.queueMasks(batch.size(), min_score);
        const std::span<const std::string> done = batch;
        takeBatch();
        // The GPU goes on with the next phrases while the CPU cuts out the masks of these.
        if (!batch.empty())
        {
            m.queueDetector(batch);
        }
        m.collectMasks(done, rgb.size(), instances);
    }
    return instances;
}

}  // namespace sam3_inference
