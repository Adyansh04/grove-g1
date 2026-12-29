// A torso and an arm of two links that swings into it: the start of a plan in a touch.

#include <gtest/gtest.h>

#include <memory>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/utils/robot_model_test_utils.hpp>
#include <vector>

#include "g1_moveit_config/start_from_touch.hpp"

namespace
{

constexpr const char* kArm = "arm";
// rad the shoulder turns towards the torso: its upper arm just touches, and it is deep inside.
constexpr double kTouch = 0.386;
constexpr double kDeep  = 1.2;

geometry_msgs::msg::Pose at(double x, double y)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x    = x;
    pose.position.y    = y;
    pose.orientation.w = 1.0;
    return pose;
}

class StartFromTouch : public ::testing::Test
{
protected:
    StartFromTouch()
    {
        moveit::core::RobotModelBuilder builder("touching_arm", "torso");
        builder.addChain(
            "torso->upper->fore",
            "revolute",
            { at(0.15, 0.0), at(0.0, 0.3) },
            urdf::Vector3(0.0, 0.0, 1.0));
        builder.addCollisionBox("torso", { 0.2, 0.2, 0.4 }, at(0.0, 0.0));
        builder.addCollisionBox("upper", { 0.02, 0.26, 0.02 }, at(0.0, 0.15));
        builder.addCollisionBox("fore", { 0.02, 0.16, 0.02 }, at(0.0, 0.10));
        builder.addGroupChain("torso", "fore", kArm);
        scene_ = std::make_shared<planning_scene::PlanningScene>(builder.build());
    }

    /// The arm stands with its shoulder turned @p shoulder rad.
    void stand(double shoulder)
    {
        scene_->getCurrentStateNonConst().setJointGroupPositions(
            kArm,
            std::vector<double>{ shoulder, 0.0 });
        scene_->getCurrentStateNonConst().update();
    }

    /// What StepOutOfTouch makes of a request that starts where the arm stands.
    planning_interface::MotionPlanRequest stepped() const
    {
        planning_interface::MotionPlanRequest request;
        request.group_name = kArm;
        moveit::core::robotStateToRobotStateMsg(scene_->getCurrentState(), request.start_state);
        EXPECT_TRUE(static_cast<bool>(g1_moveit_config::StepOutOfTouch().adapt(scene_, request)));
        return request;
    }

    /// A plan of two points from @p start, a second long, as FromMeasuredStart hands it on.
    planning_interface::MotionPlanResponse planned(const moveit::core::RobotState& start) const
    {
        moveit::core::RobotState end(start);
        end.setJointGroupPositions(kArm, std::vector<double>{ -0.5, 0.0 });
        planning_interface::MotionPlanResponse response;
        response.trajectory =
            std::make_shared<robot_trajectory::RobotTrajectory>(scene_->getRobotModel(), kArm);
        response.trajectory->addSuffixWayPoint(start, 0.0);
        response.trajectory->addSuffixWayPoint(end, 1.0);
        planning_interface::MotionPlanRequest request;
        request.group_name = kArm;
        g1_moveit_config::FromMeasuredStart().adapt(scene_, request, response);
        return response;
    }

    moveit::core::RobotState startOf(const planning_interface::MotionPlanRequest& request) const
    {
        moveit::core::RobotState state(scene_->getCurrentState());
        moveit::core::robotStateMsgToRobotState(request.start_state, state);
        state.update();
        return state;
    }

    static double shoulderOf(const moveit::core::RobotState& state)
    {
        return *state.getJointPositions("torso-upper-joint");
    }

    planning_scene::PlanningScenePtr scene_;
};

TEST_F(StartFromTouch, AStartThatIsClearStaysAsItIs)
{
    stand(0.2);
    ASSERT_FALSE(scene_->isStateColliding(kArm));
    const moveit::core::RobotState start = startOf(stepped());
    EXPECT_NEAR(shoulderOf(start), 0.2, 1e-9);
    EXPECT_EQ(planned(start).trajectory->getWayPointCount(), 2U);
}

TEST_F(StartFromTouch, APlanBeginsClearOfTheTouchAndTheArmGetsThereFirst)
{
    stand(kTouch);
    ASSERT_TRUE(scene_->isStateColliding(kArm));
    const moveit::core::RobotState start = startOf(stepped());
    EXPECT_FALSE(scene_->isStateColliding(start, kArm));
    EXPECT_LT(shoulderOf(start), kTouch);
    EXPECT_NEAR(shoulderOf(start), kTouch, 0.3);

    const auto trajectory = planned(start).trajectory;
    ASSERT_EQ(trajectory->getWayPointCount(), 3U);
    EXPECT_NEAR(shoulderOf(trajectory->getWayPoint(0)), kTouch, 1e-9);
    EXPECT_NEAR(shoulderOf(trajectory->getWayPoint(1)), shoulderOf(start), 1e-9);
    // No joint faster than 0.2 rad/s out of the touch.
    EXPECT_GE(
        trajectory->getWayPointDurationFromPrevious(1),
        (kTouch - shoulderOf(start)) / 0.2 - 1e-9);
}

TEST_F(StartFromTouch, AnArmDeepInsideSomethingIsLeftForMoveItToRefuse)
{
    stand(kDeep);
    ASSERT_TRUE(scene_->isStateColliding(kArm));
    EXPECT_NEAR(shoulderOf(startOf(stepped())), kDeep, 1e-9);
}

TEST_F(StartFromTouch, APlanAskedForFromAnotherPlaceKeepsItsStart)
{
    stand(kTouch);
    moveit::core::RobotState elsewhere(scene_->getCurrentState());
    elsewhere.setJointGroupPositions(kArm, std::vector<double>{ -0.4, 0.0 });
    EXPECT_EQ(planned(elsewhere).trajectory->getWayPointCount(), 2U);
}

}  // namespace
