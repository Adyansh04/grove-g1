#pragma once

#include <cstddef>
#include <filesystem>
#include <memory>
#include <opencv2/core.hpp>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace sam3_inference
{

/** @brief One instance SAM 3 found for a prompt. */
struct Instance
{
    /// The prompt that found it.
    std::string label;
    /// Detection score times the prompt's presence score, 0 to 1.
    float score{ 0.0F };
    /// Bounding box of the mask in the image, pixels.
    cv::Rect box;
    /// CV_8UC1 mask cropped to `box`, 255 inside the instance.
    cv::Mat mask;
};

/** @brief Where the model files are and how to build engines from them. */
struct EngineConfig
{
    /// Holds the graphs `export_sam3.py` writes, `sam3_<part>.<precision>.onnx`, with their
    /// external weight files.
    std::filesystem::path model_dir;
    /// Engines are loaded from here as `sam3_<part>.<precision>.engine`. One is built from its
    /// ONNX graph when it is missing, or when the graph, the TensorRT version or `phrases_at_once`
    /// changed since it was built (recorded next to it in `<engine>.source`). Engines only run on
    /// the GPU and TensorRT version they were built with.
    std::filesystem::path engine_dir;
    /// The graphs' precision, as in their file names: `export_sam3.py --precision`.
    std::string precision{ "fp16" };
    /// CLIP's BPE vocabulary (`bpe_simple_vocab_16e6.txt`, plain or `.gz`).
    std::filesystem::path vocabulary_path;
    /// Scratch memory the builder may use, bytes.
    std::size_t workspace_bytes{ std::size_t{ 2 } << 30 };
    /// Distinct prompts whose text features stay on the GPU; the cache is emptied beyond this.
    std::size_t max_cached_prompts{ 64 };
    /// Prompts the detector takes in one run; each takes about 70 MB of GPU memory.
    std::size_t phrases_at_once{ 4 };
};

/**
 * @brief Time spent by the last `segment` call, milliseconds.
 * @details As the caller saw it: what the GPU did while the CPU cut out masks is not counted.
 */
struct Timing
{
    /// Resizing the image, and queueing its upload.
    double preprocess_ms{ 0.0 };
    /// The image encoder, once per call.
    double image_encoder_ms{ 0.0 };
    /// The text encoder, for prompts not cached yet.
    double text_encoder_ms{ 0.0 };
    /// Waiting for the detector, which takes the prompts in batches.
    double detector_ms{ 0.0 };
    /// The mask decoder, once per prompt that found something.
    double mask_decoder_ms{ 0.0 };
    /// Cutting the instances out of their masks.
    double postprocess_ms{ 0.0 };
};

/**
 * @brief A failed CUDA call.
 * @details Apart from running out of memory, a CUDA error stays for the life of the process.
 */
class CudaFailure : public std::runtime_error
{
public:
    /**
     * @brief Makes the failure.
     * @param what The failed call and CUDA's text.
     * @param out_of_memory Whether the GPU ran out of memory.
     */
    CudaFailure(const std::string& what, bool out_of_memory)
      : std::runtime_error(what)
      , out_of_memory_(out_of_memory)
    {}

    /** @return Whether the GPU ran out of memory: a later call can work. */
    [[nodiscard]] bool outOfMemory() const noexcept { return out_of_memory_; }

private:
    bool out_of_memory_;
};

/**
 * @class Sam3Engine
 * @brief SAM 3.1's open-vocabulary image detector as four TensorRT engines.
 * @details The image encoder runs once per image, the text encoder once per new prompt (its
 * features stay on the GPU), the detector once per batch of prompts, and the mask decoder once per
 * prompt that found something. The engines share one block of activation memory, since they run one
 * after another.
 *
 * @warning Not thread-safe: one call at a time.
 */
class Sam3Engine
{
public:
    /**
     * @brief Loads the engines, building them from the ONNX graphs first if needed.
     * @param config Model and engine locations.
     * @throws std::runtime_error If there is no usable GPU, a graph or engine is missing or does
     * not load, its tensors do not have the expected types and sizes, or the GPU cannot hold it.
     */
    explicit Sam3Engine(const EngineConfig& config);
    ~Sam3Engine();
    Sam3Engine(const Sam3Engine&)            = delete;
    Sam3Engine& operator=(const Sam3Engine&) = delete;

    /**
     * @brief Finds the instances of each prompt in an image.
     * @param rgb CV_8UC3 image, RGB order, any size. Images larger than the 1008 x 1008 model input
     * are shrunk without antialiasing, unlike SAM 3's PyTorch processor, so their scores and masks
     * can differ slightly from it.
     * @param prompts Phrases to look for, e.g. "red cube".
     * @param min_score Instances scoring below this are left out, 0 to 1.
     * @return Instances of every prompt, prompts in the given order, best first within each.
     * @throws std::invalid_argument If the image is not CV_8UC3 or is empty.
     * @throws std::runtime_error If a CUDA or TensorRT call fails.
     */
    [[nodiscard]] std::vector<Instance>
    segment(const cv::Mat& rgb, std::span<const std::string> prompts, float min_score);

    /** @brief Time spent by the last `segment` call. */
    [[nodiscard]] const Timing& timing() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace sam3_inference
