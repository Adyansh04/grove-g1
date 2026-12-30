/**
 * @file grasping.cpp
 * @brief Choosing a grasp: the top-down goal, generated candidates, and the plan drawn in RViz.
 */

#include <geometric_shapes/shapes.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <moveit/collision_detection/collision_common.hpp>
#include <moveit/collision_detection/collision_matrix.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <numbers>
#include <optional>
#include <string>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <utility>
#include <vector>

#include "g1_manipulation/g1_manipulation_server_node.hpp"
#include "g1_manipulation/grasp_filter.hpp"

namespace g1_manipulation
{

namespace
{

constexpr double kCandidateArrowLengthM = 0.06;
// What the object rests on, in the scratch scene that checks a hand's clearance of it: slabs under
// the object's base, as wide as a hand reaches round it, one for the hand as the arm brings it and
// one for the closing fingers. Only the hand and the wrist are checked against them; the rest of
// the arm, which hangs beside the body, meets the pick's own narrower slab.
constexpr const char* kSupportId        = "support";
constexpr const char* kClosingSupportId = "support_closing";
// The pick's own slab under the rest of the arm, as publishSupport() puts it in the planning
// scene: a forearm the descent would drive into it fails the descent, so it fails the candidate.
constexpr const char* kArmSupportId  = "support_arm";
constexpr double      kSupportSideM  = 0.6;
constexpr double      kSupportDepthM = 0.2;
// m. Padding on the other objects in that scene, and how near a detection's centre must lie to the
// target's to be the target itself, listed again under its bare name.
constexpr double kNeighbourPaddingM = 0.01;
constexpr double kSameObjectM       = 0.02;
// Shares of a hand's motion checked: fingers sweep out along the approach before curling back.
constexpr std::array<double, 5> kCloseShares = { 0.0, 0.25, 0.5, 0.75, 1.0 };
// Kinematic solves tried per pregrasp: one from the arm as it stands, the rest from random seeds,
// since one solve's elbow can collide, or stop the hand on its way in, where another's does not.
constexpr int kIkSeeds = 8;
// m. Steps a grasp that would strike is backed off along its approach, up to
// grasp_max_backoff_m.
constexpr double kBackoffStepM     = 0.005;
constexpr double kGraspAxisLengthM = 0.05;
constexpr double kLabelHeightM     = 0.02;
constexpr double kLabelLiftM       = 0.03;
// How soon a stop is noticed while a grasp generator works.
constexpr auto kCancelPoll = std::chrono::milliseconds(100);

Eigen::Isometry3d isometryOf(const geometry_msgs::msg::Pose& pose)
{
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.translation()     = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    out.linear()          = Eigen::Quaterniond(
                       pose.orientation.w,
                       pose.orientation.x,
                       pose.orientation.y,
                       pose.orientation.z)
                       .normalized()
                       .toRotationMatrix();
    return out;
}

geometry_msgs::msg::Point offsetBy(const geometry_msgs::msg::Point& from, const tf2::Vector3& by)
{
    geometry_msgs::msg::Point to;
    to.x = from.x + by.x();
    to.y = from.y + by.y();
    to.z = from.z + by.z();
    return to;
}

visualization_msgs::msg::Marker arrow(
    const std::string& frame, const std::string& ns, int id, const geometry_msgs::msg::Point& tail,
    const geometry_msgs::msg::Point& head, float r, float g, float b)
{
    visualization_msgs::msg::Marker marker;
    // Unstamped, so RViz draws it at the latest transform.
    marker.header.frame_id = frame;
    marker.ns              = ns;
    marker.id              = id;
    marker.type            = visualization_msgs::msg::Marker::ARROW;
    marker.action          = visualization_msgs::msg::Marker::ADD;
    marker.points          = { tail, head };
    marker.scale.x         = 0.004;
    marker.scale.y         = 0.010;
    marker.scale.z         = 0.012;
    marker.color.r         = r;
    marker.color.g         = g;
    marker.color.b         = b;
    marker.color.a         = 0.9F;
    return marker;
}

}  // namespace

geometry_msgs::msg::Pose G1ManipulationServer::graspFrameGoal(
    const geometry_msgs::msg::Pose& object_pose, double object_height_m, const ArmContext& arm) const
{
    return topGraspGoal(
        object_pose,
        object_height_m,
        grasp_depth_below_top_m_,
        min_grip_height_m_,
        grasp_rpy_,
        arm.is_left);
}

std::optional<geometry_msgs::msg::Pose> G1ManipulationServer::heldPlaceGoal(
    MoveGroup& group, const ArmContext& arm, const moveit_msgs::msg::AttachedCollisionObject& held,
    const geometry_msgs::msg::Point& object_at, double turn_rad)
{
    if (held.object.header.frame_id != arm.palm_link || held.object.primitive_poses.empty())
    {
        return std::nullopt;
    }
    tf2::Transform palm;
    tf2::Transform origin;
    tf2::Transform box;
    tf2::fromMsg(group.getCurrentPose(arm.palm_link).pose, palm);
    tf2::fromMsg(held.object.pose, origin);
    tf2::fromMsg(held.object.primitive_poses.front(), box);
    geometry_msgs::msg::Point held_at;
    tf2::toMsg((palm * origin * box).getOrigin(), held_at);
    return carriedTo(group.getCurrentPose(arm.grasp_frame).pose, held_at, object_at, turn_rad);
}

double G1ManipulationServer::placeTurn(
    MoveGroup& group, const ArmContext& arm, const moveit_msgs::msg::AttachedCollisionObject& held,
    const geometry_msgs::msg::Point& object_at, const Cancelled& cancelled)
{
    const moveit::core::RobotStatePtr now = group.getCurrentState(1.0);
    if (now == nullptr)
    {
        return 0.0;
    }
    const moveit::core::JointModelGroup*     jmg = now->getJointModelGroup(arm.arm_group);
    moveit::core::RobotState                 attempt(*now);
    std::vector<moveit::core::RobotStatePtr> way;
    // The arm at a pose, from where it is and from random seeds, until one solution is accepted.
    const auto solves = [&](const geometry_msgs::msg::Pose& pose, const auto& accepted) {
        for (int seed = 0; seed < kIkSeeds && !stopAsked(cancelled); ++seed)
        {
            attempt = *now;
            if (seed > 0)
            {
                attempt.setToRandomPositions(jmg);
            }
            if (attempt.setFromIK(jmg, pose, arm.grasp_frame, ik_timeout_s_))
            {
                attempt.update();
                if (accepted())
                {
                    return true;
                }
            }
        }
        return false;
    };
    std::optional<double> both_ends;
    for (const int step : { 0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6 })
    {
        const double turn = step * std::numbers::pi / 6.0;
        const auto   goal = heldPlaceGoal(group, arm, held, object_at, turn);
        if (!goal)
        {
            return 0.0;
        }
        geometry_msgs::msg::Pose above = *goal;
        above.position.z += place_approach_height_m_;
        bool stands = false;
        // Only above is checked against the scene: at the surface itself the hand may touch it.
        const bool lowers = solves(above, [&] {
            if (!touching(attempt, arm.arm_group).value_or("").empty())
            {
                return false;
            }
            stands = true;
            return lineFrom(attempt, *jmg, arm.grasp_frame, *goal, way) >= 1.0;
        });
        if (lowers)
        {
            return turn;
        }
        if (stands && !both_ends && solves(*goal, [] { return true; }))
        {
            both_ends = turn;
        }
    }
    return both_ends.value_or(0.0);
}

double G1ManipulationServer::lineFrom(
    const moveit::core::RobotState& from, const moveit::core::JointModelGroup& group,
    const std::string& link, const geometry_msgs::msg::Pose& to,
    std::vector<moveit::core::RobotStatePtr>& way) const
{
    way.clear();
    return moveit::core::CartesianInterpolator::computeCartesianPath(
        &from,
        &group,
        way,
        from.getLinkModel(link),
        EigenSTL::vector_Isometry3d{ isometryOf(to) },
        /*global_reference_frame=*/true,
        moveit::core::MaxEEFStep(cartesian_step_m_),
        moveit::core::CartesianPrecision());
}

std::optional<double> G1ManipulationServer::handBelowHeldM(
    MoveGroup& group, const ArmContext& arm, const moveit_msgs::msg::AttachedCollisionObject& held,
    double held_height_m)
{
    const moveit::core::RobotStatePtr state = group.getCurrentState(1.0);
    if (held.object.header.frame_id != arm.palm_link || held.object.primitive_poses.empty() ||
        state == nullptr)
    {
        return std::nullopt;
    }
    const moveit::core::JointModelGroup* hand = state->getJointModelGroup(arm.hand_group);
    if (hand == nullptr)
    {
        return std::nullopt;
    }
    tf2::Transform palm;
    tf2::Transform origin;
    tf2::Transform box;
    tf2::fromMsg(group.getCurrentPose(arm.palm_link).pose, palm);
    tf2::fromMsg(held.object.pose, origin);
    tf2::fromMsg(held.object.primitive_poses.front(), box);
    const double base_z = (palm * origin * box).getOrigin().z() - (0.5 * held_height_m);
    // Each link's collision box, corner by corner: a few millimetres lower than its mesh at most.
    // Through the release too: fingers curled under an object sweep lower as they open.
    std::map<std::string, double> open;
    hand->getVariableDefaultPositions("pinch_ready", open);
    std::map<std::string, double> grip;
    for (const auto& [joint, value] : open)
    {
        grip[joint] = state->getVariablePosition(joint);
    }
    double lowest_z = std::numeric_limits<double>::infinity();
    for (const double share : kCloseShares)
    {
        for (const auto& [joint, from] : grip)
        {
            state->setVariablePosition(joint, from + (share * (open[joint] - from)));
        }
        state->update();
        for (const moveit::core::LinkModel* link : hand->getLinkModels())
        {
            if (link->getShapes().empty())
            {
                continue;
            }
            const Eigen::Vector3d   half = 0.5 * link->getShapeExtentsAtOrigin();
            const Eigen::Isometry3d frame =
                state->getGlobalLinkTransform(link) *
                Eigen::Translation3d(link->getCenteredBoundingBoxOffset());
            for (int corner = 0; corner < 8; ++corner)
            {
                const Eigen::Vector3d at(
                    (corner & 1) != 0 ? half.x() : -half.x(),
                    (corner & 2) != 0 ? half.y() : -half.y(),
                    (corner & 4) != 0 ? half.z() : -half.z());
                lowest_z = std::min(lowest_z, (frame * at).z());
            }
        }
    }
    if (!std::isfinite(lowest_z))
    {
        return std::nullopt;
    }
    return base_z - lowest_z;
}

std::optional<g1_msgs::srv::GenerateGrasps::Response> G1ManipulationServer::requestGrasps(
    const std::string& object_id, const ArmContext& arm, std::string& why,
    const Cancelled& cancelled)
{
    if (!grasps_->wait_for_service(std::chrono::milliseconds(500)))
    {
        why = std::string("no grasp generator is serving ") + grasps_->get_service_name();
        return std::nullopt;
    }
    auto request       = std::make_shared<g1_msgs::srv::GenerateGrasps::Request>();
    request->object_id = object_id;
    request->hand      = arm.is_left ? "left" : "right";

    // Waited on, not spun: re-entering the executor from a goal thread deadlocks.
    using Clock         = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::duration<double>(grasp_timeout_s_);
    auto       future   = grasps_->async_send_request(request);
    while (future.wait_for(kCancelPoll) != std::future_status::ready)
    {
        const bool stopped = stopAsked(cancelled);
        if (!stopped && Clock::now() < deadline)
        {
            continue;
        }
        grasps_->remove_pending_request(future);
        why =
            stopped ?
                "cancelled" :
                std::format("the grasp generator did not answer within {:.1f} s", grasp_timeout_s_);
        return std::nullopt;
    }
    const auto response = future.get();
    if (!response->ok)
    {
        why = "the grasp generator refused: " + response->message;
        return std::nullopt;
    }
    return std::move(*response);
}

geometry_msgs::msg::Point placeOffset(
    const geometry_msgs::msg::Pose& surface, const geometry_msgs::msg::Vector3& size,
    const geometry_msgs::msg::Point& preferred, double margin_m, double container_m)
{
    geometry_msgs::msg::Point offset;
    if (std::max(size.x, size.y) <= container_m)
    {
        return offset;
    }
    const double yaw = tf2::getYaw(surface.orientation);
    const double dx  = preferred.x - surface.position.x;
    const double dy  = preferred.y - surface.position.y;
    // Into the surface's frame, then kept inside its footprint less the margin.
    const double local_x = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double local_y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const double half_x  = std::max(0.0, 0.5 * size.x - margin_m);
    const double half_y  = std::max(0.0, 0.5 * size.y - margin_m);
    offset.x             = std::clamp(local_x, -half_x, half_x);
    offset.y             = std::clamp(local_y, -half_y, half_y);
    return offset;
}

geometry_msgs::msg::Pose
atOffset(const geometry_msgs::msg::Pose& surface, const geometry_msgs::msg::Point& offset)
{
    const double             yaw = tf2::getYaw(surface.orientation);
    geometry_msgs::msg::Pose out = surface;
    out.position.x += std::cos(yaw) * offset.x - std::sin(yaw) * offset.y;
    out.position.y += std::sin(yaw) * offset.x + std::cos(yaw) * offset.y;
    return out;
}

geometry_msgs::msg::Pose carriedTo(
    const geometry_msgs::msg::Pose& hand, const geometry_msgs::msg::Point& held_at,
    const geometry_msgs::msg::Point& object_at, double turn_rad)
{
    const auto            vector_of = [](const auto& p) { return tf2::Vector3(p.x, p.y, p.z); };
    const tf2::Quaternion turn(tf2::Vector3(0.0, 0.0, 1.0), turn_rad);
    tf2::Quaternion       held_so;
    tf2::fromMsg(hand.orientation, held_so);
    const tf2::Vector3 from_object = vector_of(hand.position) - vector_of(held_at);

    geometry_msgs::msg::Pose out;
    tf2::toMsg(vector_of(object_at) + tf2::quatRotate(turn, from_object), out.position);
    out.orientation = tf2::toMsg(turn * held_so);
    return out;
}

std::optional<std::vector<G1ManipulationServer::GraspPlan>> G1ManipulationServer::chooseGrasps(
    const Detection& detection, const geometry_msgs::msg::Pose& object_pose, const ArmContext& arm,
    std::string& why, std::vector<ConsideredGrasp>* verdicts, const Cancelled& cancelled)
{
    // GraspGenX describes one hand; the other keeps the grasp from the object's box.
    const bool generated =
        grasp_source_ == "generated" &&
        std::ranges::find(generated_grasp_arms_, arm.is_left ? "left" : "right") !=
            generated_grasp_arms_.end();
    if (!generated)
    {
        GraspPlan plan;
        plan.grasp    = graspFrameGoal(object_pose, detection.bbox.size.z, arm);
        plan.pregrasp = plan.grasp;
        plan.pregrasp.position.z += approach_height_m_;
        plan.origin = "top-down";
        return std::vector{ plan };
    }

    const auto response = requestGrasps(idOf(detection), arm, why, cancelled);
    if (!response)
    {
        return std::nullopt;
    }
    if (response->grasps.empty())
    {
        why = "the grasp generator found no grasp on '" + idOf(detection) + "'";
        return std::vector<GraspPlan>{};
    }
    MoveGroup* group = groupFor(arm.arm_group);
    if (group == nullptr)
    {
        why = "no planning group called " + arm.arm_group;
        return std::nullopt;
    }
    const moveit::core::RobotStatePtr state = group->getCurrentState();
    if (state == nullptr)
    {
        why = "no current state to solve a grasp against";
        return std::nullopt;
    }
    const moveit::core::JointModelGroup* jmg      = state->getJointModelGroup(arm.arm_group);
    const moveit::core::JointModelGroup* hand_jmg = state->getJointModelGroup(arm.hand_group);
    std::map<std::string, double>        ready;
    std::map<std::string, double>        open;
    std::map<std::string, double>        closed;
    if (hand_jmg == nullptr || !hand_jmg->getVariableDefaultPositions("pinch_ready", ready) ||
        !hand_jmg->getVariableDefaultPositions("open", open) ||
        !hand_jmg->getVariableDefaultPositions("closed", closed))
    {
        why = "no '" + arm.hand_group + "' group with pinch_ready, open and closed states";
        return std::nullopt;
    }
    // No generator sees what the object stands on. The arm carries the hand in, so the wrist and
    // the hand as it comes keep their margin from the object's base; the closing fingers may reach
    // under the object as far as theirs, a touch each finger's force limit keeps light.
    planning_scene::PlanningScene support(state->getRobotModel());
    const double                  base_z = object_pose.position.z - (0.5 * detection.bbox.size.z);
    for (const auto& [id, clearance_m] :
         { std::pair{ kSupportId, grasp_surface_clearance_m_ },
           std::pair{ kClosingSupportId, grasp_closing_clearance_m_ } })
    {
        Eigen::Isometry3d slab = Eigen::Isometry3d::Identity();
        slab.translation()     = Eigen::Vector3d(
            object_pose.position.x,
            object_pose.position.y,
            base_z + clearance_m - (0.5 * kSupportDepthM));
        support.getWorldNonConst()->addToObject(
            id,
            std::make_shared<const shapes::Box>(kSupportSideM, kSupportSideM, kSupportDepthM),
            slab);
    }
    {
        Eigen::Isometry3d slab = Eigen::Isometry3d::Identity();
        slab.translation()     = Eigen::Vector3d(
            object_pose.position.x + (0.5 * (pick_support_reach_m_[1] - pick_support_reach_m_[0])),
            object_pose.position.y,
            base_z - (0.5 * pick_support_thickness_m_));
        support.getWorldNonConst()->addToObject(
            kArmSupportId,
            std::make_shared<const shapes::Box>(
                pick_support_reach_m_[0] + pick_support_reach_m_[1],
                2.0 * pick_support_half_width_m_,
                pick_support_thickness_m_),
            slab);
    }
    std::vector<std::string> guarded = hand_jmg->getLinkModelNamesWithCollisionGeometry();
    std::vector<std::string> upper_arm;
    for (const std::string& link : jmg->getLinkModelNamesWithCollisionGeometry())
    {
        (link.find("wrist") != std::string::npos ? guarded : upper_arm).push_back(link);
    }
    const auto guard =
        [&guarded](collision_detection::AllowedCollisionMatrix& matrix, const std::string& body) {
            matrix.setDefaultEntry(body, true);
            for (const std::string& link : guarded)
            {
                matrix.setEntry(body, link, false);
            }
        };
    collision_detection::AllowedCollisionMatrix acm = support.getAllowedCollisionMatrix();
    // The other objects in view, so the hand neither lands on nor closes into a neighbour. Wider
    // ones are surfaces, which the slab stands for.
    vision_msgs::msg::Detection3DArray seen;
    {
        const std::lock_guard<std::mutex> lock(objects_mutex_);
        seen = objects_;
    }
    int neighbours = 0;
    for (const Detection& other : seen.detections)
    {
        if (other.results.empty() ||
            std::max(other.bbox.size.x, other.bbox.size.y) > place_container_max_m_)
        {
            continue;
        }
        const auto at = toPlanningFrame(other.results.front().pose.pose, seen.header.frame_id);
        if (!at || std::hypot(
                       at->position.x - object_pose.position.x,
                       at->position.y - object_pose.position.y,
                       at->position.z - object_pose.position.z) < kSameObjectM)
        {
            continue;
        }
        const std::string name = "neighbour_" + std::to_string(neighbours++);
        support.getWorldNonConst()->addToObject(
            name,
            std::make_shared<const shapes::Box>(
                other.bbox.size.x + (2.0 * kNeighbourPaddingM),
                other.bbox.size.y + (2.0 * kNeighbourPaddingM),
                other.bbox.size.z + (2.0 * kNeighbourPaddingM)),
            isometryOf(*at));
        guard(acm, name);
    }
    collision_detection::AllowedCollisionMatrix arriving = acm;
    guard(arriving, kSupportId);
    arriving.setDefaultEntry(kClosingSupportId, true);
    arriving.setDefaultEntry(kArmSupportId, true);
    for (const std::string& link : upper_arm)
    {
        arriving.setEntry(kArmSupportId, link, false);
    }
    collision_detection::AllowedCollisionMatrix closing = acm;
    guard(closing, kClosingSupportId);
    closing.setDefaultEntry(kSupportId, true);
    closing.setDefaultEntry(kArmSupportId, true);
    // The fingers' way: as the arm brings them in, to where they begin to feel for the object, and
    // as far as they may close on it.
    using Fingers            = std::map<std::string, double>;
    const auto [start, stop] = closeFractions(
        std::max(detection.bbox.size.x, detection.bbox.size.y),
        std::min(detection.bbox.size.x, detection.bbox.size.y));
    const auto between = [](const Fingers& from, const Fingers& to, double share) {
        Fingers at = from;
        for (auto& [joint, value] : at)
        {
            const auto there = to.find(joint);
            value += there != to.end() ? share * (there->second - value) : 0.0;
        }
        return at;
    };
    std::vector<Fingers> way;
    way.reserve(2 * kCloseShares.size());
    for (const double share : kCloseShares)
    {
        way.push_back(between(ready, between(open, closed, start), share));
    }
    for (const double share : kCloseShares)
    {
        way.push_back(between(open, closed, start + (share * (stop - start))));
    }
    // What blocked the candidates, so a pick with none left says what to move.
    std::map<std::string, int> struck;
    const auto                 clears = [&](moveit::core::RobotState& candidate) {
        for (std::size_t step = 0; step < way.size(); ++step)
        {
            for (const auto& [joint, position] : way[step])
            {
                candidate.setVariablePosition(joint, position);
            }
            candidate.update();
            collision_detection::CollisionRequest request;
            request.contacts = true;
            collision_detection::CollisionResult result;
            support.getCollisionEnv()
                ->checkRobotCollision(request, result, candidate, step > 0 ? closing : arriving);
            if (result.collision)
            {
                if (!result.contacts.empty())
                {
                    const auto& [first, second] = result.contacts.begin()->first;
                    ++struck[std::format("{} on {}", first, second)];
                }
                return false;
            }
        }
        return true;
    };
    // One scratch state for every candidate: a RobotState copy allocates per joint and link.
    moveit::core::RobotState attempt(*state);

    const auto record =
        [verdicts](const geometry_msgs::msg::Pose& pose, ConsideredGrasp::Verdict verdict) {
            if (verdicts != nullptr)
            {
                verdicts->push_back({ pose, verdict });
            }
        };
    int                    considered = 0;
    int                    tilted     = 0;
    int                    backward   = 0;
    int                    off_centre = 0;
    int                    blocked    = 0;
    int                    unchecked  = 0;
    int                    no_way_in  = 0;
    int                    reachable  = 0;
    int                    clear      = 0;
    std::vector<GraspPlan> plans;
    // Backed off: the pads meet short of the object's centre, so these follow the ones seated as
    // generated. With no way in found from the pregrasp these come last: a 50 ms solve near the
    // edge of reach misses postures OMPL's own goal sampling finds.
    std::vector<GraspPlan> backed;
    std::vector<GraspPlan> grasp_only;
    int                    solved_for = 0;
    // The arm followed from a pregrasp along the straight line in, the hand as it is. Both ends can
    // have solutions that no line joins: the arm runs into a joint's limit between them. Only this
    // arm's touches count: the other may rest against the body.
    collision_detection::CollisionRequest of_this_arm;
    of_this_arm.group_name = arm.arm_group;
    std::vector<moveit::core::RobotStatePtr> line;
    const auto                               follows_in = [&](const moveit::core::RobotState& from,
                                const geometry_msgs::msg::Pose& to) {
        return lineFrom(from, *jmg, arm.grasp_frame, to, line) >= 1.0 &&
               std::ranges::none_of(line, [&](const auto& on_the_way) {
                   collision_detection::CollisionResult result;
                   on_the_way->update();
                   support.checkCollision(of_this_arm, result, *on_the_way, arriving);
                   return result.collision;
               });
    };
    for (std::size_t i = 0; i < response->grasps.size() && solved_for < max_grasp_candidates_ &&
                            std::cmp_less(plans.size(), grasp_tries_);
         ++i)
    {
        // Sorted best first, so the first one under the bar ends the list.
        if (i < response->scores.size() && response->scores[i] < min_grasp_score_)
        {
            break;
        }
        ++considered;

        const auto in_planning_frame = toPlanningFrame(
            response->grasps[i],
            response->header.frame_id,
            rclcpp::Time(response->header.stamp));
        if (!in_planning_frame)
        {
            continue;
        }
        // The generator's +z is the approach; past the limit the hand reaches up through the
        // surface.
        // Coming back at the robot from beyond the object, the hand reaches round it: rarely
        // reachable, and the reach sweeps the object.
        const bool too_steep = approachTiltRad(*in_planning_frame) > max_approach_tilt_rad_;
        if (too_steep || approachAxis(*in_planning_frame)[0] < min_approach_forward_)
        {
            record(*in_planning_frame, ConsideredGrasp::Verdict::kTilted);
            ++(too_steep ? tilted : backward);
            continue;
        }

        // The generator describes the right hand; the left's grasps come back mirrored.
        const geometry_msgs::msg::Pose goal = applyGripperOffset(
            *in_planning_frame,
            arm.is_left ? graspgen_offset_mirrored_ : graspgen_offset_);
        // A grip by a rim or an edge holds on the close and slips out in the lift.
        if (std::hypot(
                goal.position.x - object_pose.position.x,
                goal.position.y - object_pose.position.y,
                goal.position.z - object_pose.position.z) > max_grip_offset_m_)
        {
            record(*in_planning_frame, ConsideredGrasp::Verdict::kOffCentre);
            ++off_centre;
            continue;
        }
        ++solved_for;
        // Back along the approach, not straight up: a side grasp has a ceiling above it.
        const std::array<double, 3> axis = approachAxis(*in_planning_frame);
        const auto backed_off            = [&axis](geometry_msgs::msg::Pose pose, double by_m) {
            pose.position.x -= axis[0] * by_m;
            pose.position.y -= axis[1] * by_m;
            pose.position.z -= axis[2] * by_m;
            return pose;
        };
        GraspPlan plan;
        plan.candidate = *in_planning_frame;
        // A grasp seated a little shallower still holds, where one driven into the table breaks a
        // finger: backed off along its own approach until the hand clears, within the limit.
        bool   solved = false;
        bool   safe   = false;
        double back_m = 0.0;
        for (int step = 0; step * kBackoffStepM <= grasp_max_backoff_m_ + 1e-9; ++step)
        {
            back_m     = step * kBackoffStepM;
            plan.grasp = backed_off(goal, back_m);
            // Reset per solve: a failed setFromIK leaves the state where it gave up.
            attempt = *state;
            if (!attempt.setFromIK(jmg, plan.grasp, arm.grasp_frame, ik_timeout_s_))
            {
                continue;
            }
            solved = true;
            if (clears(attempt))
            {
                safe = true;
                break;
            }
        }
        if (!solved)
        {
            record(*in_planning_frame, ConsideredGrasp::Verdict::kUnreachable);
            continue;
        }
        ++reachable;
        if (!safe)
        {
            record(*in_planning_frame, ConsideredGrasp::Verdict::kStrikes);
            continue;
        }
        ++clear;
        plan.pregrasp = backed_off(plan.grasp, approach_standoff_m_);
        plan.origin   = std::format(
            "generated candidate {} of {}, score {:.2f}{}",
            i,
            response->grasps.size(),
            i < response->scores.size() ? response->scores[i] : 0.0F,
            back_m > 0.0 ? std::format(", backed off {:.0f} mm", 1000.0 * back_m) : "");
        // The planner fails a pregrasp the arm cannot stand at only after its whole budget, and a
        // solve from kinematics alone may put the arm through the scene or the robot: a few
        // solves, from the arm as it is and from random seeds, for one clear with a way in.
        bool        pregrasp_solved = false;
        bool        stands_clear    = false;
        std::string pregrasp_touches;
        for (int seed = 0; seed < kIkSeeds; ++seed)
        {
            attempt = *state;
            if (seed > 0)
            {
                attempt.setToRandomPositions(jmg);
            }
            if (!attempt.setFromIK(jmg, plan.pregrasp, arm.grasp_frame, ik_timeout_s_))
            {
                continue;
            }
            attempt.update();
            const std::optional<std::string> pairs = touching(attempt, arm.arm_group);
            if (pairs && !pairs->empty())
            {
                if (!pregrasp_solved)
                {
                    pregrasp_touches = *pairs;
                }
                pregrasp_solved = true;
                continue;
            }
            // Kept when move_group could not be asked, and counted so the log says so.
            unchecked += pairs || pregrasp_solved ? 0 : 1;
            pregrasp_solved = true;
            pregrasp_touches.clear();
            stands_clear = true;
            if (follows_in(attempt, plan.grasp))
            {
                attempt.copyJointGroupPositions(jmg, plan.arm_at_pregrasp);
                break;
            }
        }
        if (!pregrasp_solved)
        {
            grasp_only.push_back(std::move(plan));
            continue;
        }
        if (!stands_clear)
        {
            RCLCPP_INFO(
                get_logger(),
                "skipping the %s: at its pregrasp %s",
                plan.origin.c_str(),
                pregrasp_touches.c_str());
            ++blocked;
            continue;
        }
        if (plan.arm_at_pregrasp.empty())
        {
            ++no_way_in;
            grasp_only.push_back(std::move(plan));
            continue;
        }
        if (back_m > 0.0)
        {
            backed.push_back(std::move(plan));
        }
        else
        {
            plans.push_back(std::move(plan));
        }
    }
    for (std::vector<GraspPlan>* fallback : { &backed, &grasp_only })
    {
        for (GraspPlan& plan : *fallback)
        {
            if (std::cmp_greater_equal(plans.size(), grasp_tries_))
            {
                break;
            }
            plans.push_back(std::move(plan));
        }
    }
    // The first is the one drawn as chosen; the rest wait in case MoveIt finds no way to it.
    if (!plans.empty())
    {
        record(plans.front().candidate, ConsideredGrasp::Verdict::kChosen);
    }
    // Each filter's share, so a pick that keeps few grasps says which one to look at.
    const std::string breakdown = std::format(
        "{} of {} offered considered: {} approach past level, {} back at the robot, {} grip off "
        "centre, {} reachable at the grasp, {} of those clear of the table and the neighbours, {} "
        "of those blocked at the pregrasp, {} with no straight way in, {} kept with the pregrasp "
        "unchecked",
        considered,
        response->grasps.size(),
        tilted,
        backward,
        off_centre,
        reachable,
        clear,
        blocked,
        no_way_in,
        unchecked);
    RCLCPP_INFO(
        get_logger(),
        "grasps for '%s': %s; %zu kept",
        idOf(detection).c_str(),
        breakdown.c_str(),
        plans.size());
    if (plans.empty())
    {
        why = "no candidate was usable: " + breakdown;
        for (const auto& [pair, count] : struck)
        {
            why += std::format("; {}: {}", pair, count);
        }
    }
    return plans;
}

void G1ManipulationServer::publishGraspPlan(
    const GraspPlan* plan, const std::vector<ConsideredGrasp>& verdicts)
{
    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray markers;
    Marker                               clear;
    clear.action = Marker::DELETEALL;
    markers.markers.push_back(clear);

    // Each candidate ends at its gripper frame, along the direction the hand travels.
    int id = 0;
    for (const ConsideredGrasp& candidate : verdicts)
    {
        const std::array<double, 3> axis = approachAxis(candidate.pose);
        const tf2::Vector3          back(
            -axis[0] * kCandidateArrowLengthM,
            -axis[1] * kCandidateArrowLengthM,
            -axis[2] * kCandidateArrowLengthM);
        const bool chosen = candidate.verdict == ConsideredGrasp::Verdict::kChosen;
        const bool tilted = candidate.verdict == ConsideredGrasp::Verdict::kTilted ||
                            candidate.verdict == ConsideredGrasp::Verdict::kOffCentre ||
                            candidate.verdict == ConsideredGrasp::Verdict::kStrikes;
        markers.markers.push_back(arrow(
            planning_frame_,
            "candidates",
            id++,
            offsetBy(candidate.pose.position, back),
            candidate.pose.position,
            chosen ? 0.1F : 1.0F,
            chosen ? 0.9F : (tilted ? 0.15F : 0.6F),
            0.15F));
    }

    if (plan != nullptr)
    {
        // After the gripper offset: where the grasp frame is actually sent.
        tf2::Quaternion orientation;
        tf2::fromMsg(plan->grasp.orientation, orientation);
        const tf2::Matrix3x3 rotation(orientation);
        for (int column = 0; column < 3; ++column)
        {
            const tf2::Vector3 axis = rotation.getColumn(column) * kGraspAxisLengthM;
            markers.markers.push_back(arrow(
                planning_frame_,
                "grasp",
                column,
                plan->grasp.position,
                offsetBy(plan->grasp.position, axis),
                column == 0 ? 1.0F : 0.0F,
                column == 1 ? 1.0F : 0.0F,
                column == 2 ? 1.0F : 0.0F));
        }
        markers.markers.push_back(arrow(
            planning_frame_,
            "approach",
            0,
            plan->pregrasp.position,
            plan->grasp.position,
            0.1F,
            0.8F,
            1.0F));

        Marker& label         = markers.markers.emplace_back();
        label.header.frame_id = planning_frame_;
        label.ns              = "label";
        label.type            = Marker::TEXT_VIEW_FACING;
        label.action          = Marker::ADD;
        label.text            = plan->origin;
        label.scale.z         = kLabelHeightM;
        label.pose.position   = plan->pregrasp.position;
        label.pose.position.z += kLabelLiftM;
        label.pose.orientation.w = 1.0;
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0F;
    }
    grasp_plan_pub_->publish(markers);
}

}  // namespace g1_manipulation
