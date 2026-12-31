#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>

#include "tensorrt_engine/cuda_failure.hpp"
#include "tensorrt_engine/served_model.hpp"

namespace tensorrt_engine
{
namespace
{

using namespace std::chrono_literals;

class ServedModelTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    ServedModelTest() { executor_.add_node(node_); }

    std::unique_ptr<ServedModel<int>>
    serve(const ServingSettings& settings, std::function<std::unique_ptr<int>()> load)
    {
        return std::make_unique<ServedModel<int>>(
            *node_,
            "the model",
            std::move(load),
            settings,
            node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive),
            [this] { ++ended_; });
    }

    void spin(std::chrono::milliseconds span)
    {
        const auto until = std::chrono::steady_clock::now() + span;
        while (std::chrono::steady_clock::now() < until)
        {
            executor_.spin_once(10ms);
        }
    }

    rclcpp::Node::SharedPtr                   node_ = std::make_shared<rclcpp::Node>("serving");
    rclcpp::executors::SingleThreadedExecutor executor_;
    int                                       ended_ = 0;
};

TEST_F(ServedModelTest, LoadsAtTheStartAndIsFreedWhileNobodyAsks)
{
    int  loads = 0;
    auto model = serve(
        { .idle_unload_s = 0.3, .idle_check_s = 0.1, .load_retry_s = 1.0, .preload = true },
        [&] {
            ++loads;
            return std::make_unique<int>(7);
        });
    spin(200ms);
    EXPECT_EQ(loads, 1);
    spin(600ms);
    EXPECT_FALSE(model->answer([&] { EXPECT_EQ(model->get(), 7); }).has_value());
    EXPECT_EQ(loads, 2) << "it was idle, and loads again for a request";
}

TEST_F(ServedModelTest, AFailedRequestIsAnsweredAndTheProcessGoesOn)
{
    auto model = serve({ .preload = false }, [] { return std::make_unique<int>(7); });
    EXPECT_EQ(
        model->answer([] { throw std::runtime_error("no points"); }),
        "the model failed: no points");
    EXPECT_TRUE(model->answer([] { throw CudaFailure("out of memory", true); }).has_value());
    spin(1200ms);
    EXPECT_EQ(ended_, 0);
}

TEST_F(ServedModelTest, ACudaErrorThatStaysEndsTheProcessHoweverOftenAClientAsks)
{
    auto model = serve({ .load_retry_s = 0.0, .preload = false }, []() -> std::unique_ptr<int> {
        throw CudaFailure("unknown error", false);
    });
    for (int asked = 0; asked < 4; ++asked)
    {
        EXPECT_TRUE(model->answer([&] { static_cast<void>(model->get()); }).has_value());
        spin(400ms);
    }
    EXPECT_GE(ended_, 1);
}

TEST_F(ServedModelTest, RefusesSettingsThatMakeNoSense)
{
    const auto declared = [](double check_s) {
        rclcpp::Node node(
            "settings",
            rclcpp::NodeOptions().parameter_overrides({ { "idle_check_s", check_s } }));
        return ServingSettings::declare(node);
    };
    EXPECT_DOUBLE_EQ(declared(2.0).idle_check_s, 2.0);
    EXPECT_THROW(static_cast<void>(declared(0.0)), std::invalid_argument);
}

}  // namespace
}  // namespace tensorrt_engine
