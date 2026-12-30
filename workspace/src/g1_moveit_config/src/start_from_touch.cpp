#include "g1_moveit_config/start_from_touch.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <moveit/collision_detection/collision_common.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <random>
#include <rclcpp/logging.hpp>
#include <string>
#include <vector>

namespace g1_moveit_config
{
namespace
{

using collision_detection::CollisionResult;
using planning_scene::PlanningScene;

// m. An arm sags a millimetre or two into a touch. One that is not clear of it when the points that
// touch have moved this far is no sagged arm, and its start is left for MoveIt to refuse.
constexpr double kShallowM = 0.01;
// How far round the touch is searched, rad a joint, nearest first, and how often at each distance:
// a check takes a fraction of a millisecond.
constexpr std::array<double, 2> kReachRad = { 0.01, 0.02 };
constexpr int                   kTries    = 200;
// Twice as far as it had to go, or the arm sags back into the touch.
constexpr double kFurther = 2.0;
// rad a joint between two states checked on the way out.
constexpr double kCheckEveryRad = 0.005;
// rad/s. Slower than any planned motion: the arm may lean on what it touches.
constexpr double kStepRadps = 0.2;
// More than any touch near its edge has: two meshes touch in a contact for each pair of triangles.
constexpr std::size_t kMaxContacts = 1000;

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

/// Every contact of @p group in @p state.
CollisionResult::ContactMap contactsOf(
    const PlanningScene& scene, const moveit::core::RobotState& state, const std::string& group)
{
    collision_detection::CollisionRequest request;
    request.group_name            = group;
    request.contacts              = true;
    request.max_contacts          = kMaxContacts;
    request.max_contacts_per_pair = kMaxContacts;
    CollisionResult result;
    scene.checkCollision(request, result, state);
    return result.contacts;
}

/// The farthest a point of the robot that touches something in @p from has moved in @p to, m.
double travel(
    const CollisionResult::ContactMap& touching, const moveit::core::RobotState& from,
    const moveit::core::RobotState& to)
{
    double most = 0.0;
    for (const auto& [pair, contacts] : touching)
    {
        for (const std::string& name : { pair.first, pair.second })
        {
            const moveit::core::AttachedBody* held = from.getAttachedBody(name);
            const moveit::core::LinkModel*    link = held != nullptr ?
                                                         held->getAttachedLink() :
                                                     from.getRobotModel()->hasLinkModel(name) ?
                                                         from.getRobotModel()->getLinkModel(name) :
                                                         nullptr;
            if (link == nullptr)
            {
                continue;
            }
            const Eigen::Isometry3d moved =
                to.getGlobalLinkTransform(link) * from.getGlobalLinkTransform(link).inverse();
            for (const collision_detection::Contact& contact : contacts)
            {
                most = std::max(most, ((moved * contact.pos) - contact.pos).norm());
            }
        }
    }
    return most;
}

/// Whether the way from @p from to @p to only leaves what @p group touches at its start: nothing
/// else is met on it, and no touch grows.
bool leavesOnly(
    const PlanningScene& scene, const moveit::core::RobotState& from,
    const moveit::core::RobotState& to, const std::string& group,
    const CollisionResult::ContactMap& touching)
{
    const moveit::core::JointModelGroup* joints = from.getJointModelGroup(group);
    const int                            steps =
        std::max(1, static_cast<int>(std::ceil(farthest(from, to, *joints) / kCheckEveryRad)));
    moveit::core::RobotState here(from);
    for (int step = 1; step <= steps; ++step)
    {
        from.interpolate(to, static_cast<double>(step) / steps, here, joints);
        here.update();
        for (const auto& [pair, contacts] : contactsOf(scene, here, group))
        {
            // Counted: the depth of two meshes is that of one pair of triangles, and jumps about.
            const auto before = touching.find(pair);
            if (before == touching.end() || contacts.size() > before->second.size())
            {
                return false;
            }
        }
    }
    return true;
}

}  // namespace

std::optional<moveit::core::RobotState> clearOfTouch(
    const PlanningScene& scene, const moveit::core::RobotState& touching, const std::string& group)
{
    const moveit::core::JointModelGroup* joints = touching.getJointModelGroup(group);
    if (joints == nullptr)
    {
        return std::nullopt;
    }
    const CollisionResult::ContactMap at_start = contactsOf(scene, touching, group);
    // One seed: the same touch is always left the same way.
    std::mt19937                           random(1);
    std::uniform_real_distribution<double> aside(-1.0, 1.0);
    std::vector<double>                    from;
    touching.copyJointGroupPositions(joints, from);
    std::vector<double> to(from.size());
    // The state at a share of the way to `to`, where it is clear and the way there allowed.
    const auto stepped = [&](double share) -> std::optional<moveit::core::RobotState> {
        std::vector<double> positions(from.size());
        std::ranges::transform(from, to, positions.begin(), [share](double a, double b) {
            return a + (share * (b - a));
        });
        moveit::core::RobotState state(touching);
        state.setJointGroupPositions(joints, positions);
        state.update();
        if (state.satisfiesBounds(joints) && !scene.isStateColliding(state, group) &&
            leavesOnly(scene, touching, state, group, at_start))
        {
            return state;
        }
        return std::nullopt;
    };
    for (const double reach : kReachRad)
    {
        for (int i = 0; i < kTries; ++i)
        {
            std::ranges::transform(from, to.begin(), [&](double position) {
                return position + (reach * aside(random));
            });
            const auto clear = stepped(1.0);
            if (!clear || travel(at_start, touching, *clear) > kShallowM)
            {
                continue;
            }
            const auto further = stepped(kFurther);
            return further ? further : clear;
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
    // Time to get there, not a point of the plan's own where the arm is: MoveIt checks a plan's
    // points again as it runs, and would stop the arm at one in the touch.
    res.trajectory->setWayPointDurationFromPrevious(0, away / kStepRadps);
}

}  // namespace g1_moveit_config

PLUGINLIB_EXPORT_CLASS(g1_moveit_config::StepOutOfTouch, planning_interface::PlanningRequestAdapter)
PLUGINLIB_EXPORT_CLASS(
    g1_moveit_config::FromMeasuredStart, planning_interface::PlanningResponseAdapter)
