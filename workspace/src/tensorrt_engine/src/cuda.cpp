#include "tensorrt_engine/cuda.hpp"

#include <cuda_runtime_api.h>
#include <driver_types.h>

#include <cstddef>
#include <filesystem>
#include <format>
#include <iostream>
#include <source_location>
#include <string_view>
#include <utility>

#include "tensorrt_engine/cuda_failure.hpp"

namespace tensorrt_engine
{
namespace
{

// For destructors, which cannot throw.
void reportCuda(cudaError_t status, std::string_view what) noexcept
{
    if (status != cudaSuccess)
    {
        std::cerr << "[tensorrt_engine] " << what << " failed: " << cudaGetErrorString(status)
                  << '\n';
    }
}

}  // namespace

void checkCuda(cudaError_t status, std::string_view what, std::source_location where)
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

DeviceBuffer::DeviceBuffer(std::size_t bytes, std::string_view label)
  : bytes_(bytes)
{
    void* data = nullptr;
    checkCuda(cudaMalloc(&data, bytes), std::format("cudaMalloc of {} ({} bytes)", label, bytes));
    data_ = static_cast<std::byte*>(data);
}

DeviceBuffer::DeviceBuffer(DeviceBuffer&& other) noexcept
  : data_(std::exchange(other.data_, nullptr))
  , bytes_(std::exchange(other.bytes_, 0))
{}

DeviceBuffer& DeviceBuffer::operator=(DeviceBuffer&& other) noexcept
{
    std::swap(data_, other.data_);
    std::swap(bytes_, other.bytes_);
    return *this;
}

DeviceBuffer::~DeviceBuffer()
{
    if (data_ != nullptr)
    {
        reportCuda(cudaFree(data_), "cudaFree");
    }
}

PinnedBuffer::PinnedBuffer(std::size_t bytes, std::string_view label)
  : bytes_(bytes)
{
    void* data = nullptr;
    checkCuda(
        cudaMallocHost(&data, bytes),
        std::format("cudaMallocHost of {} ({} bytes)", label, bytes));
    data_ = static_cast<std::byte*>(data);
}

PinnedBuffer::PinnedBuffer(PinnedBuffer&& other) noexcept
  : data_(std::exchange(other.data_, nullptr))
  , bytes_(std::exchange(other.bytes_, 0))
{}

PinnedBuffer& PinnedBuffer::operator=(PinnedBuffer&& other) noexcept
{
    std::swap(data_, other.data_);
    std::swap(bytes_, other.bytes_);
    return *this;
}

PinnedBuffer::~PinnedBuffer()
{
    if (data_ != nullptr)
    {
        reportCuda(cudaFreeHost(data_), "cudaFreeHost");
    }
}

CudaStream::CudaStream() { checkCuda(cudaStreamCreate(&stream_), "cudaStreamCreate"); }

CudaStream::~CudaStream()
{
    if (stream_ != nullptr)
    {
        reportCuda(cudaStreamSynchronize(stream_), "cudaStreamSynchronize");
        reportCuda(cudaStreamDestroy(stream_), "cudaStreamDestroy");
    }
}

void CudaStream::copy(
    void* to, const void* from, std::size_t bytes, cudaMemcpyKind kind,
    std::source_location where) const
{
    checkCuda(cudaMemcpyAsync(to, from, bytes, kind, stream_), "cudaMemcpyAsync", where);
}

void CudaStream::wait(std::string_view what) const
{
    checkCuda(cudaStreamSynchronize(stream_), what);
}

CudaEvent::CudaEvent() { checkCuda(cudaEventCreate(&event_), "cudaEventCreate"); }

CudaEvent::~CudaEvent()
{
    if (event_ != nullptr)
    {
        reportCuda(cudaEventDestroy(event_), "cudaEventDestroy");
    }
}

void CudaEvent::record(const CudaStream& stream) const
{
    checkCuda(cudaEventRecord(event_, stream.get()), "cudaEventRecord");
}

void CudaEvent::wait(std::string_view what) const { checkCuda(cudaEventSynchronize(event_), what); }

}  // namespace tensorrt_engine
