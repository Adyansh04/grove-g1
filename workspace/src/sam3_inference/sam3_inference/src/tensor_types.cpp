#include "sam3_inference/tensor_types.hpp"

#include <cstddef>

namespace sam3_inference
{

std::size_t elementSize(ElementType type) noexcept
{
    switch (type)
    {
        case ElementType::kFloat32:
        case ElementType::kInt32:
            return 4;
        case ElementType::kFloat16:
        case ElementType::kBfloat16:
            return 2;
        case ElementType::kInt64:
            return 8;
        case ElementType::kInt8:
        case ElementType::kUint8:
        case ElementType::kBool:
            return 1;
    }
    return 1;
}

}  // namespace sam3_inference
