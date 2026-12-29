#include "g1_moveit_config/start_from_touch.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <random>
#include <rclcpp/logging.hpp>
#include <vector>

namespace g1_moveit_config
{
namespace
{

// How far round the touch is searched, rad a joint, nearest first, and how often at each distance:
// a check takes a fraction of a millisecond.
constexpr std::array<double, 4> kReachRad = { 0.02, 0.05, 0.10, 0.15 };
constexpr int                   kTries    = 50;
// Twice as far as it had to go, or the arm sags back into the touch.
constexpr double kFurther = 2.0;
// rad/s. Slower than any planned motion: the arm may lean on what it touches.
constexpr double kStepRadps = 0.2;

rclcpp::Logger logger() { return rclcpp::get_logger("start_from_touch"); }

/// The most any joint of @p group moves between two states, rad.
double farthest(
    const moveit::core::RobotState& from, const moveit::core::RobotState& to,
    const moveit::core::JointModelGroup& group)
{
    double most = 0.0;
    for (const moveit::core::JointModel* joint : group.getActiveJointModels())
    {
        most = std::max(most, from.distance(to, joint));
    }
    return most;
}

}  // namespace

std::optional<moveit::core::RobotState> clearOfTouch(
    const planning_scene::PlanningScene& scene, const moveit::core::RobotState& touching,
    const std::string& group)
{
    const moveit::core::JointModelGroup* joints = touching.getJointModelGroup(group);
    if (joints == nullptr)
    {
        return std::nullopt;
    }
    // One seed: the same touch is always left the same way.
    std::mt19937                           random(1);
    std::uniform_real_distribution<double> aside(-1.0, 1.0);
    std::vector<double>                    from;
    touching.copyJointGroupPositions(joints, from);
    std::vector<double>      to(from.size());
    moveit::core::RobotState state(touching);
    const auto               clear = [&](const std::vector<double>& positions) {
        state.setJointGroupPositions(joints, positions);
        state.update();
        return state.satisfiesBounds(joints) && !scene.isStateColliding(state, group);
    };
    for (const double reach : kReachRad)
    {
        for (int i = 0; i < kTries; ++i)
        {
            std::ranges::transform(from, to.begin(), [&](double position) {
                return position + (reach * aside(random));
            });
            if (!clear(to))
            {
                continue;
            }
            std::vector<double> further(from.size());
            std::ranges::transform(from, to, further.begin(), [](double a, double b) {
                return a + (kFurther * (b - a));
            });
            if (!clear(further))
            {
                state.setJointGroupPositions(joints, to);
                state.update();
            }
            return state;
        }
    }
    return std::nullopt;
}

std::string StepOutOfTouch::getDescription() const { return "StepOutOfTouch"; }

moveit::core::MoveItErrorCode StepOutOfTouch::adapt(
    const planning_scene::PlanningSceneConstPtr& planning_scene,
    planning_interface::MotionPlanRequest&       req) const
{
    moveit::core::RobotState start = planning_scene->getCurrentState();
    moveit::core::robotStateMsgToRobotState(planning_scene->getTransforms(), req.start_state, start);
    start.update();
    const bool known = start.getRobotModel()->hasJointModelGroup(req.group_name);
    if (known && planning_scene->isStateColliding(start, req.group_name))
    {
        if (const auto clear = clearOfTouch(*planning_scene, start, req.group_name))
        {
            RCLCPP_INFO(
                logger(),
                "%s starts in a touch: it steps %.2f rad out of it first",
                req.group_name.c_str(),
                farthest(start, *clear, *start.getJointModelGroup(req.group_name)));
            moveit::core::robotStateToRobotStateMsg(*clear, req.start_state);
        }
    }
    return { moveit::core::MoveItErrorCode::SUCCESS, "", getDescription() };
}

std::string FromMeasuredStart::getDescription() const { return "FromMeasuredStart"; }

void FromMeasuredStart::adapt(
    const planning_scene::PlanningSceneConstPtr& planning_scene,
    const planning_interface::MotionPlanRequest& req,
    planning_interface::MotionPlanResponse&      res) const
{
    if (!res.trajectory || res.trajectory->empty() || res.trajectory->getGroup() == nullptr)
    {
        return;
    }
    moveit::core::RobotState here = planning_scene->getCurrentState();
    here.update();
    const double away =
        farthest(here, res.trajectory->getFirstWayPoint(), *res.trajectory->getGroup());
    // A plan asked for from another start, to look ahead, begins farther off than any step.
    if (away <= 0.0 || away > kFurther * kReachRad.back() ||
        !planning_scene->isStateColliding(here, req.group_name))
    {
        return;
    }
    here.zeroVelocities();
    here.zeroAccelerations();
    res.trajectory->addPrefixWayPoint(here, 0.0);
    res.trajectory->setWayPointDurationFromPrevious(1, away / kStepRadps);
}

}  // namespace g1_moveit_config

PLUGINLIB_EXPORT_CLASS(g1_moveit_config::StepOutOfTouch, planning_interface::PlanningRequestAdapter)
PLUGINLIB_EXPORT_CLASS(
    g1_moveit_config::FromMeasuredStart, planning_interface::PlanningResponseAdapter)
