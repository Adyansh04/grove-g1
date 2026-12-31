#include "sam3_inference/cut_out.hpp"

#include <algorithm>
#include <numeric>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace sam3_inference
{
namespace
{

struct Stretch
{
    cv::Range source;
    cv::Range target;
};

// The stretch of an axis to scale so that the source's pixels in `inside` come out right. It holds
// whole periods of the two sizes' ratio, after which the sampling repeats: scaled alone, it is
// sampled where the whole axis would be.
Stretch stretchAround(cv::Range inside, int source, int target)
{
    const int common = std::gcd(source, target);
    const int step   = source / common;
    // One pixel more on each side: the scaled mask fades out between it and the last inside.
    const int first = std::max(inside.start - 1, 0) / step;
    const int last  = (std::min(inside.end + 1, source) + step - 1) / step;
    return { .source = { first * step, last * step },
             .target = { first * (target / common), last * (target / common) } };
}

}  // namespace

CutOut cutOut(const cv::Mat& logits, cv::Size image_size)
{
    const cv::Rect coarse = cv::boundingRect(logits > 0.0F);
    if (coarse.empty())
    {
        return {};
    }
    const Stretch x = stretchAround({ coarse.x, coarse.br().x }, logits.cols, image_size.width);
    const Stretch y = stretchAround({ coarse.y, coarse.br().y }, logits.rows, image_size.height);
    cv::Mat       scaled;
    cv::resize(
        logits(y.source, x.source),
        scaled,
        cv::Size(x.target.size(), y.target.size()),
        0.0,
        0.0,
        cv::INTER_LINEAR);
    const cv::Mat  inside = scaled > 0.0F;
    const cv::Rect box    = cv::boundingRect(inside);
    if (box.empty())
    {
        return {};
    }
    return { .box = box + cv::Point(x.target.start, y.target.start), .mask = inside(box).clone() };
}

}  // namespace sam3_inference
