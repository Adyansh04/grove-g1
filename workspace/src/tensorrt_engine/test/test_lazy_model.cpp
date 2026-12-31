#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "tensorrt_engine/lazy_model.hpp"

namespace tensorrt_engine
{
namespace
{

using std::chrono::hours;
using std::chrono::seconds;

TEST(LazyModel, LoadsOnceAndOnlyWhenAskedFor)
{
    int            loads = 0;
    LazyModel<int> model(
        [&] {
            ++loads;
            return std::make_unique<int>(7);
        },
        hours(1));
    EXPECT_EQ(loads, 0);
    EXPECT_EQ(model.get(), 7);
    EXPECT_EQ(model.get(), 7);
    EXPECT_EQ(loads, 1);
}

TEST(LazyModel, IsFreedOnlyWhenIdleAndLoadsAgain)
{
    int            loads = 0;
    LazyModel<int> model([&] { return std::make_unique<int>(++loads); }, hours(1));
    EXPECT_FALSE(model.freeIfIdle(seconds(0))) << "nothing is loaded";
    EXPECT_EQ(model.get(), 1);
    EXPECT_FALSE(model.freeIfIdle(hours(1)));
    EXPECT_TRUE(model.freeIfIdle(seconds(0)));
    EXPECT_FALSE(model.freeIfIdle(seconds(0)));
    EXPECT_EQ(model.get(), 2);
}

TEST(LazyModel, AFailedLoadIsAnsweredWithItsReasonUntilTheRetry)
{
    int        loads = 0;
    const auto fail  = [&]() -> std::unique_ptr<int> {
        throw std::runtime_error("no graph " + std::to_string(++loads));
    };
    LazyModel<int> patient(fail, hours(1));
    EXPECT_THROW(static_cast<void>(patient.get()), std::runtime_error);
    try
    {
        static_cast<void>(patient.get());
        FAIL() << "a second load must fail at once";
    }
    catch (const std::runtime_error& e)
    {
        EXPECT_STREQ(e.what(), "no graph 1");
    }
    EXPECT_EQ(loads, 1);

    LazyModel<int> eager(fail, seconds(0));
    EXPECT_THROW(static_cast<void>(eager.get()), std::runtime_error);
    EXPECT_THROW(static_cast<void>(eager.get()), std::runtime_error);
    EXPECT_EQ(loads, 3);
}

}  // namespace
}  // namespace tensorrt_engine
