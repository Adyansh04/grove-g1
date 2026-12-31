#ifndef G1_MOVEIT_CONFIG__START_FROM_TOUCH_HPP_
#define G1_MOVEIT_CONFIG__START_FROM_TOUCH_HPP_

/**
 * @file start_from_touch.hpp
 * @brief Planning for an arm that rests against something by a hair.
 *
 * The arm holds its posture with an error, so one that ends near the torso or a table can sag into
 * it by a fraction of a millimetre. MoveIt plans nothing from a start in collision, and such an arm
 * would never move again. Two adapters of the planning pipeline take it out: StepOutOfTouch has the
 * plan begin at the nearest posture that is clear, and FromMeasuredStart gives the arm the time to
 * get there from where it is.
 */

#include <moveit/planning_interface/planning_request_adapter.hpp>
#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <optional>
#include <string>

namespace g1_moveit_config
{

/**
 * @brief The nearest posture found around @p touching in which @p group touches nothing.
 *
 * @param scene What there is to touch, and what may be touched.
 * @param touching A state whose group is in collision.
 * @param group The planning group whose joints may move.
 * @return The state with the group a little further out than it had to go, at most 0.04 rad a joint
 *         from @p touching, on a way that meets nothing else and goes no deeper; nothing when no
 * such state is found, as for an arm more than a centimetre inside something.
 */
std::optional<moveit::core::RobotState> clearOfTouch(
    const planning_scene::PlanningScene& scene, const moveit::core::RobotState& touching,
    const std::string& group);

/** @brief Has a plan whose start is in a touch begin at the nearest posture that is not. */
class StepOutOfTouch : public planning_interface::PlanningRequestAdapter
{
public:
    [[nodiscard]] std::string getDescription() const override;
    /// Succeeds always: a start clearOfTouch() finds no way out of is left for
    /// CheckStartStateCollision.
    [[nodiscard]] moveit::core::MoveItErrorCode adapt(
        const planning_scene::PlanningSceneConstPtr& planning_scene,
        planning_interface::MotionPlanRequest&       req) const override;
};

/**
 * @brief Gives a plan that StepOutOfTouch had begin elsewhere the time to get to its first point.
 *
 * The controller moves the arm from where it is to that point in this time. It has to lie within
 * MoveIt's `allowed_start_tolerance` of the arm. Belongs behind the adapter that times the
 * trajectory.
 */
class FromMeasuredStart : public planning_interface::PlanningResponseAdapter
{
public:
    [[nodiscard]] std::string getDescription() const override;
    void                      adapt(
                             const planning_scene::PlanningSceneConstPtr& planning_scene,
                             const planning_interface::MotionPlanRequest& req,
                             planning_interface::MotionPlanResponse&      res) const override;
};

}  // namespace g1_moveit_config

#endif  // G1_MOVEIT_CONFIG__START_FROM_TOUCH_HPP_
