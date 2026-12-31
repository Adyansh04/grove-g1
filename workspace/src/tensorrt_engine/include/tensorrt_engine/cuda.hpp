#pragma once

#include <cuda_runtime_api.h>
#include <driver_types.h>

#include <cstddef>
#include <exception>
#include <source_location>
#include <string_view>

#include "tensorrt_engine/cuda_failure.hpp"

namespace tensorrt_engine
{

/**
 * @brief Throws for a failed CUDA call.
 * @param status What the call returned.
 * @param what The call, for the message.
 * @param where Where it was made.
 * @throws CudaFailure If `status` is not success.
 */
void checkCuda(
    cudaError_t status, std::string_view what,
    std::source_location where = std::source_location::current());

/**
 * @brief Runs a call of a library that throws plain errors for CUDA's too.
 * @details A CUDA error that stays shows at any later call, so one is made when the library throws.
 * @param call What to run.
 * @return What it returns.
 * @throws CudaFailure In place of the library's error when CUDA works no more in this process.
 */
template <typename Call>
decltype(auto) namingCudaFailures(const Call& call)
{
    try
    {
        return call();
    }
    catch (const CudaFailure&)
    {
        throw;
    }
    catch (const std::exception& e)
    {
        checkCuda(cudaDeviceSynchronize(), e.what());
        throw;
    }
}

/** @brief GPU memory with an owner. */
class DeviceBuffer
{
public:
    /** @brief Holds nothing. */
    DeviceBuffer() = default;

    /**
     * @brief Allocates.
     * @param bytes How much.
     * @param label What for, for the message of a failure.
     * @throws CudaFailure If the GPU has not that much left.
     */
    DeviceBuffer(std::size_t bytes, std::string_view label);
    DeviceBuffer(DeviceBuffer&& other) noexcept;
    DeviceBuffer& operator=(DeviceBuffer&& other) noexcept;
    DeviceBuffer(const DeviceBuffer&)            = delete;
    DeviceBuffer& operator=(const DeviceBuffer&) = delete;
    ~DeviceBuffer();

    /** @return The address of the byte at `offset`. */
    [[nodiscard]] std::byte* at(std::size_t offset = 0) const noexcept { return data_ + offset; }

    /** @return The size, bytes. */
    [[nodiscard]] std::size_t bytes() const noexcept { return bytes_; }

private:
    std::byte*  data_{ nullptr };
    std::size_t bytes_{ 0 };
};

/** @brief Page-locked host memory, so that copies to and from the GPU run beside the CPU. */
class PinnedBuffer
{
public:
    /** @brief Holds nothing. */
    PinnedBuffer() = default;

    /**
     * @brief Allocates.
     * @param bytes How much.
     * @param label What for, for the message of a failure.
     * @throws CudaFailure If it cannot be had.
     */
    PinnedBuffer(std::size_t bytes, std::string_view label);
    PinnedBuffer(PinnedBuffer&& other) noexcept;
    PinnedBuffer& operator=(PinnedBuffer&& other) noexcept;
    PinnedBuffer(const PinnedBuffer&)            = delete;
    PinnedBuffer& operator=(const PinnedBuffer&) = delete;
    ~PinnedBuffer();

    /** @return The address of the byte at `offset`. */
    [[nodiscard]] std::byte* at(std::size_t offset = 0) const noexcept { return data_ + offset; }

    /**
     * @brief The buffer as an array.
     * @tparam T Element type the buffer holds.
     * @return Its first element.
     */
    template <typename T>
    [[nodiscard]] T* as() const noexcept
    {
        return static_cast<T*>(static_cast<void*>(data_));
    }

    /** @return The size, bytes. */
    [[nodiscard]] std::size_t bytes() const noexcept { return bytes_; }

private:
    std::byte*  data_{ nullptr };
    std::size_t bytes_{ 0 };
};

/**
 * @brief A CUDA stream: the work queued on it runs in order.
 * @details Its destructor waits for that work, so what the work reads and writes must be destroyed
 * after it.
 */
class CudaStream
{
public:
    /** @throws CudaFailure If CUDA has no usable GPU. */
    CudaStream();
    CudaStream(const CudaStream&)            = delete;
    CudaStream& operator=(const CudaStream&) = delete;
    CudaStream(CudaStream&&)                 = delete;
    CudaStream& operator=(CudaStream&&)      = delete;
    ~CudaStream();

    /** @return The stream. */
    [[nodiscard]] cudaStream_t get() const noexcept { return stream_; }

    /**
     * @brief Queues a copy. Host memory must stay valid until it has run, unless it is not pinned.
     * @param to Where to.
     * @param from Where from.
     * @param bytes How much.
     * @param kind Which way.
     * @param where Where the copy was asked for.
     * @throws CudaFailure If CUDA refuses.
     */
    void copy(
        void* to, const void* from, std::size_t bytes, cudaMemcpyKind kind,
        std::source_location where = std::source_location::current()) const;

    /**
     * @brief Blocks until everything queued has run.
     * @param what What was queued, for the message.
     * @throws CudaFailure If some of it failed.
     */
    void wait(std::string_view what) const;

private:
    cudaStream_t stream_{ nullptr };
};

/** @brief A point in a stream the host waits for while later work is already queued. */
class CudaEvent
{
public:
    /** @throws CudaFailure If CUDA has no usable GPU. */
    CudaEvent();
    CudaEvent(const CudaEvent&)            = delete;
    CudaEvent& operator=(const CudaEvent&) = delete;
    CudaEvent(CudaEvent&&)                 = delete;
    CudaEvent& operator=(CudaEvent&&)      = delete;
    ~CudaEvent();

    /**
     * @brief Marks the point the stream has got to.
     * @param stream The stream.
     * @throws CudaFailure If CUDA refuses.
     */
    void record(const CudaStream& stream) const;

    /**
     * @brief Blocks until the marked point is reached.
     * @param what What was queued before it, for the message.
     * @throws CudaFailure If some of it failed.
     */
    void wait(std::string_view what) const;

private:
    cudaEvent_t event_{ nullptr };
};

}  // namespace tensorrt_engine
