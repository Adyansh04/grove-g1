#include <gtest/gtest.h>

#include <cmath>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "sam3_inference/cut_out.hpp"

namespace sam3_inference
{
namespace
{

constexpr int kSide = 288;

// The instance as it comes from scaling the whole mask: what SAM 3's processor does.
CutOut cutFromWhole(const cv::Mat& logits, cv::Size image_size)
{
    cv::Mat scaled;
    cv::resize(logits, scaled, image_size, 0.0, 0.0, cv::INTER_LINEAR);
    const cv::Mat  inside = scaled > 0.0F;
    const cv::Rect box    = cv::boundingRect(inside);
    return { .box = box, .mask = inside(box).clone() };
}

// A smooth blob: positive inside the ellipse, falling off outside, with a wavy rim.
cv::Mat blob(cv::Point2f centre, cv::Size2f half_axes)
{
    cv::Mat logits(kSide, kSide, CV_32F);
    for (int y = 0; y < kSide; ++y)
    {
        for (int x = 0; x < kSide; ++x)
        {
            const float dx         = (static_cast<float>(x) - centre.x) / half_axes.width;
            const float dy         = (static_cast<float>(y) - centre.y) / half_axes.height;
            const float ripple     = 0.2F * std::sin((9.0F * dx) + (4.0F * dy));
            logits.at<float>(y, x) = 6.0F * (1.0F + ripple - (dx * dx) - (dy * dy));
        }
    }
    return logits;
}

class CutOutAtSize : public ::testing::TestWithParam<cv::Size>
{
};

TEST_P(CutOutAtSize, EqualsTheWholeMaskScaled)
{
    const std::vector<cv::Mat> masks{
        blob({ 140.0F, 90.0F }, { 30.0F, 12.0F }),   // in the middle
        blob({ 3.0F, 280.0F }, { 40.0F, 25.0F }),    // over a corner
        blob({ 144.0F, 144.0F }, { 900.0F, 5.0F }),  // across the whole width
        blob({ 200.3F, 31.7F }, { 0.9F, 0.8F }),     // two pixels or so
    };
    for (const cv::Mat& logits : masks)
    {
        const CutOut whole = cutFromWhole(logits, GetParam());
        const CutOut part  = cutOut(logits, GetParam());
        ASSERT_EQ(part.box, whole.box);
        if (whole.box.empty())
        {
            continue;  // too small to survive the shrinking
        }
        ASSERT_EQ(part.mask.type(), CV_8UC1);
        EXPECT_EQ(cv::countNonZero(part.mask != whole.mask), 0);
    }
}

INSTANTIATE_TEST_SUITE_P(
    Images, CutOutAtSize,
    ::testing::Values(
        cv::Size(848, 480), cv::Size(1280, 720), cv::Size(640, 480), cv::Size(1920, 1080),
        // No common divisor with the mask: the whole axis is one period.
        cv::Size(1279, 719),
        // Smaller than the mask, and exactly half of it.
        cv::Size(160, 120), cv::Size(144, 144)));

TEST(CutOutEdges, NothingInsideGivesAnEmptyBox)
{
    const cv::Mat outside(kSide, kSide, CV_32F, cv::Scalar(-1.0F));
    EXPECT_TRUE(cutOut(outside, { 848, 480 }).box.empty());
    // A logit of 0 is a probability of exactly one half: outside, as SAM 3 has it.
    const cv::Mat even = cv::Mat::zeros(kSide, kSide, CV_32F);
    EXPECT_TRUE(cutOut(even, { 848, 480 }).box.empty());
}

TEST(CutOutEdges, EverythingInsideGivesTheWholeImage)
{
    const cv::Mat inside(kSide, kSide, CV_32F, cv::Scalar(2.0F));
    const CutOut  cut = cutOut(inside, { 848, 480 });
    EXPECT_EQ(cut.box, cv::Rect(0, 0, 848, 480));
    EXPECT_EQ(cv::countNonZero(cut.mask), 848 * 480);
}

}  // namespace
}  // namespace sam3_inference
