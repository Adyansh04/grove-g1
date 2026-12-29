#pragma once

#include <stdexcept>
#include <string>

namespace tensorrt_engine
{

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

}  // namespace tensorrt_engine
