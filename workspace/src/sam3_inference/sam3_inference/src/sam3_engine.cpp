#include "sam3_inference/sam3_engine.hpp"

#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <format>
#include <iostream>
#include <map>
#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <ratio>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "sam3_inference/clip_tokenizer.hpp"
#include "sam3_inference/cut_out.hpp"
#include "sam3_inference/tensor_types.hpp"
#include "tensorrt_engine/cuda.hpp"
#include "tensorrt_engine/engine.hpp"

namespace sam3_inference
{
namespace
{

constexpr int         kInputSizePx   = 1008;
constexpr std::size_t kContextLength = 32;

using tensorrt_engine::CudaEvent;
using tensorrt_engine::CudaStream;
using tensorrt_engine::DeviceBuffer;
using tensorrt_engine::PinnedBuffer;
using Clock = std::chrono::steady_clock;

double millisecondsSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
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
            bind(tensor, buffer.at());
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
        return it->second.at(entry * entryBytes(tensor));
    }

    void run(cudaStream_t stream) const
    {
        if (!context->enqueueV3(stream))
        {
            throw std::runtime_error(std::format("TensorRT enqueue of {} failed", name));
        }
    }
};

Graph loadGraph(
    nvinfer1::IRuntime& runtime, const EngineConfig& config, const std::string& name,
    std::size_t max_batch = 1)
{
    const std::string file = name + "." + config.precision;
    Graph             graph;
    graph.name   = name;
    graph.engine = tensorrt_engine::loadEngine(
        runtime,
        { .onnx      = config.model_dir / (file + ".onnx"),
          .engine    = config.engine_dir / (file + ".engine"),
          .max_batch = static_cast<std::int64_t>(max_batch) },
        config.workspace_bytes);
    // The graphs run one after another, so they share one block of activation memory.
    graph.context.reset(graph.engine->createExecutionContext(
        nvinfer1::ExecutionContextAllocationStrategy::kUSER_MANAGED));
    if (!graph.context)
    {
        throw std::runtime_error(std::format("No execution context for {} (GPU memory?)", file));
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

    std::unique_ptr<nvinfer1::IRuntime> runtime;
    Graph                               image;
    Graph                               text;
    Graph                               detector;
    Graph                               mask_decoder;
    ClipTokenizer                       tokenizer;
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
    // Last, so that it is gone first: its work ends before the buffers it uses do.
    CudaStream stream;

    explicit Impl(const EngineConfig& config)
      : tokenizer(config.vocabulary_path)
      , max_cached_prompts(std::max<std::size_t>(1, config.max_cached_prompts))
    {
        runtime = tensorrt_engine::owned(
            nvinfer1::createInferRuntime(tensorrt_engine::logger()),
            "createInferRuntime");
        image    = loadGraph(*runtime, config, "sam3_image_encoder");
        text     = loadGraph(*runtime, config, "sam3_text_encoder");
        detector = loadGraph(
            *runtime,
            config,
            "sam3_detector",
            std::max<std::size_t>(1, config.phrases_at_once));
        mask_decoder = loadGraph(*runtime, config, "sam3_mask_decoder");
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
            g->context->setDeviceMemoryV2(activation.at(), g->engine->getDeviceMemorySizeV2());
        }
        std::cerr
            << std::format("[sam3] activation memory:{}, shared block of the largest\n", sizes);
    }

    // Stretched to the model's size, as SAM 3's processor does; the graph scales the colours.
    void encodeImage(const cv::Mat& rgb)
    {
        auto    start = Clock::now();
        cv::Mat staged(kInputSizePx, kInputSizePx, CV_8UC3, host_image.at());
        cv::resize(rgb, staged, staged.size(), 0.0, 0.0, cv::INTER_LINEAR);
        stream.copy(image.at("image"), host_image.at(), host_image.bytes(), cudaMemcpyHostToDevice);
        timing.preprocess_ms = millisecondsSince(start);
        start                = Clock::now();
        image.run(stream.get());
        stream.wait("image encoder");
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
        stream.copy(
            text.at("tokens"),
            tokens.data(),
            tokens.size() * sizeof(std::int64_t),
            cudaMemcpyHostToDevice);
        text.run(stream.get());
        for (std::size_t i = 0; i < kText.size(); ++i)
        {
            const std::size_t bytes = text.entryBytes(kText[i]);
            stream.copy(
                text_cache[i].at(slot * bytes),
                text.at(kText[i]),
                bytes,
                cudaMemcpyDeviceToDevice);
        }
        stream.wait("text encoder");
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
                stream.copy(
                    detector.at(kText[i], p),
                    text_cache[i].at(slot * bytes),
                    bytes,
                    cudaMemcpyDeviceToDevice);
            }
        }
        detector.setBatch(phrases.size());
        detector.run(stream.get());
        stream.copy(
            host_scores.at(),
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
        const std::span<const float> scores(host_scores.as<float>(), phrases * queries);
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
            stream.copy(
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
        return { mask_side, mask_side, CV_32F, host_masks.as<float>() + (i * pixels) };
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
