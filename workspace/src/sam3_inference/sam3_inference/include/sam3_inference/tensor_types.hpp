#pragma once

#include <cstddef>
#include <cstdint>

namespace sam3_inference
{

/** @brief Element types of the engines' tensors that the engine allocates, writes or reads. */
enum class ElementType : std::uint8_t
{
    /** @brief IEEE 754 single precision. */
    kFloat32,
    /** @brief IEEE 754 half precision. */
    kFloat16,
    /** @brief bfloat16: the upper 16 bits of a float32. */
    kBfloat16,
    /** @brief 32-bit signed integer. */
    kInt32,
    /** @brief 64-bit signed integer. */
    kInt64,
    /** @brief 8-bit signed integer. */
    kInt8,
    /** @brief 8-bit unsigned integer. */
    kUint8,
    /** @brief One byte per boolean. */
    kBool
};

/**
 * @brief Bytes per element of a type.
 * @param type The element type.
 * @return 1, 2, 4 or 8.
 */
[[nodiscard]] std::size_t elementSize(ElementType type) noexcept;

}  // namespace sam3_inference
