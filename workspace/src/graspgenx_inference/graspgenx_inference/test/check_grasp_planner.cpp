// Proposes grasps on a block 6 by 6 by 10 cm, for the Dex3-1, and checks what the package promises
// of them; prints how long a proposal takes. Needs a GPU and the exported model.
//
// check_grasp_planner <model dir>

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <format>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

#include "graspgenx_inference/grasp_planner.hpp"

namespace
{

using graspgenx_inference::GraspPlanner;
using graspgenx_inference::ScoredGrasp;

// Points on the top and the sides of the block, as cameras around it would see them.
std::vector<Eigen::Vector3f> block(std::size_t count)
{
    constexpr float                       kHalf = 0.03F;
    constexpr float                       kTall = 0.10F;
    std::mt19937                          draw(7);
    std::uniform_real_distribution<float> across(-kHalf, kHalf);
    std::uniform_real_distribution<float> up(0.0F, kTall);
    std::uniform_int_distribution<int>    face(0, 4);
    std::vector<Eigen::Vector3f>          points;
    points.reserve(count);
    while (points.size() < count)
    {
        const float side = across(draw);
        switch (face(draw))
        {
            case 0:
                points.emplace_back(kHalf, side, up(draw));
                break;
            case 1:
                points.emplace_back(-kHalf, side, up(draw));
                break;
            case 2:
                points.emplace_back(side, kHalf, up(draw));
                break;
            case 3:
                points.emplace_back(side, -kHalf, up(draw));
                break;
            default:
                points.emplace_back(side, across(draw), kTall);
                break;
        }
    }
    return points;
}

bool same(const std::vector<ScoredGrasp>& a, const std::vector<ScoredGrasp>& b)
{
    return std::ranges::equal(a, b, [](const ScoredGrasp& one, const ScoredGrasp& other) {
        return one.gripper.isApprox(other.gripper, 1e-5F);
    });
}

bool isPose(const ScoredGrasp& grasp)
{
    const Eigen::Matrix3f turn = grasp.gripper.linear();
    return grasp.gripper.matrix().allFinite() && turn.isUnitary(1e-3F) && turn.determinant() > 0.0F;
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 2)
    {
        std::cerr << "usage: check_grasp_planner <model dir>\n";
        return 2;
    }
    GraspPlanner                       planner(graspgenx_inference::PlannerConfig{
                              .model_dir        = argv[1],
                              .gripper          = { .open_size        = { 0.10F, 0.06F, 0.04F },
                                                    .open_centre      = { 0.0F, 0.0F, 0.07F },
                                                    .half_open_size   = { 0.04F, 0.06F, 0.04F },
                                                    .half_open_centre = { 0.007F, 0.0F, 0.06F },
                                                    .fingertip_depth  = 0.07F },
                              .diffusion_grasps = 800,
                              .top_down_grasps  = 200 });
    const std::vector<Eigen::Vector3f> points = block(2000);

    int        failed = 0;
    const auto check  = [&failed](bool holds, const char* what) {
        std::cout << std::format("{}: {}\n", holds ? "ok" : "FAILED", what);
        failed += holds ? 0 : 1;
    };
    const std::vector<ScoredGrasp> grasps = planner.propose(points, 1);
    check(!grasps.empty(), "there are grasps");
    check(std::ranges::is_sorted(grasps, std::ranges::greater{}, &ScoredGrasp::score), "best first");
    check(std::ranges::all_of(grasps, isPose), "every one is a pose");
    check(same(grasps, planner.propose(points, 1)), "one seed gives the same grasps again");
    check(!same(grasps, planner.propose(points, 2)), "another seed gives others");
    const auto refuses = [&planner](std::size_t count) {
        try
        {
            return planner.propose(block(count), 1).empty();
        }
        catch (const std::invalid_argument&)
        {
            return true;
        }
    };
    check(refuses(GraspPlanner::kMinPoints - 1), "too few points are refused");

    std::vector<double> took_ms(100);
    for (double& ms : took_ms)
    {
        const auto began = std::chrono::steady_clock::now();
        static_cast<void>(planner.propose(points, 1));
        ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began)
                 .count();
    }
    std::ranges::sort(took_ms);
    std::cout << std::format(
        "{} grasps, best score {:.2f}; {:.1f} ms a proposal (median of {}), {} MiB on the GPU\n",
        grasps.size(),
        grasps.empty() ? 0.0F : grasps.front().score,
        took_ms[took_ms.size() / 2],
        took_ms.size(),
        planner.gpuBytes() >> 20U);
    return failed == 0 ? 0 : 1;
}
