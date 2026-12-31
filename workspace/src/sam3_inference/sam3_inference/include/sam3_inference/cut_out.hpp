#pragma once

#include <opencv2/core.hpp>

namespace sam3_inference
{

/** @brief A mask cut out at its bounding box. */
struct CutOut
{
    /// Bounding box in the image, pixels; empty when nothing is inside the mask.
    cv::Rect box;
    /// CV_8UC1 mask of `box`, 255 inside.
    cv::Mat mask;
};

/**
 * @brief Scales a query's mask logits up to the image and cuts the instance out.
 * @details As SAM 3 does it: bilinear, inside where the result is above 0. Only the part of the
 * image the instance reaches is scaled, sampled exactly as the whole image would be.
 * @param logits Mask logits, CV_32FC1.
 * @param image_size Size of the image the mask is wanted for, pixels.
 * @return The instance's box and mask.
 */
[[nodiscard]] CutOut cutOut(const cv::Mat& logits, cv::Size image_size);

}  // namespace sam3_inference
