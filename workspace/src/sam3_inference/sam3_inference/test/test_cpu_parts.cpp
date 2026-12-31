#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "sam3_inference/request_checks.hpp"
#include "sam3_inference/tensor_types.hpp"

namespace sam3_inference
{
namespace
{

TEST(TensorTypes, KnowTheirSize)
{
    EXPECT_EQ(elementSize(ElementType::kFloat32), 4U);
    EXPECT_EQ(elementSize(ElementType::kFloat16), 2U);
    EXPECT_EQ(elementSize(ElementType::kBfloat16), 2U);
    EXPECT_EQ(elementSize(ElementType::kInt64), 8U);
    EXPECT_EQ(elementSize(ElementType::kUint8), 1U);
    EXPECT_EQ(elementSize(ElementType::kBool), 1U);
}

TEST(RequestChecks, RefusesNoPromptsAndBlankOnes)
{
    EXPECT_TRUE(checkPrompts(std::vector<std::string>{}).has_value());
    EXPECT_TRUE(checkPrompts(std::vector<std::string>{ "red cube", "" }).has_value());
    EXPECT_TRUE(checkPrompts(std::vector<std::string>{ "  \t" }).has_value());
    EXPECT_FALSE(checkPrompts(std::vector<std::string>{ "red cube", " t connector " }).has_value());
}

TEST(RequestChecks, ImageAgeFromTheStamp)
{
    EXPECT_FALSE(imageAgeS(-1, 0, 10.0).has_value());
    // NaN, the value_or default, fails both checks.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_NEAR(imageAgeS(8, 500000000U, 10.0).value_or(nan), 1.5, 1e-9);
    EXPECT_NEAR(imageAgeS(11, 0, 10.0).value_or(nan), -1.0, 1e-9);  // a stamp in the future
}

}  // namespace
}  // namespace sam3_inference
