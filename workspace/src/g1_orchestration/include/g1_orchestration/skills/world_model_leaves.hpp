#ifndef G1_ORCHESTRATION__SKILLS__WORLD_MODEL_LEAVES_HPP_
#define G1_ORCHESTRATION__SKILLS__WORLD_MODEL_LEAVES_HPP_

/**
 * @file world_model_leaves.hpp
 * @brief The G1's own world model leaves: a target named in words turned into a station facing
 *        it, and a turn to a map heading.
 *
 * canopy_behaviors' nodes ask for viewpoints, report them and save the world; these give the
 * G1's NavigateToPose and its turns what they take.
 */

#include <nav2_msgs/action/spin.hpp>
#include <string>

#include "g1_orchestration/port_types.hpp"
#include "g1_orchestration/ros_action_node.hpp"
#include "g1_orchestration/service_leaf.hpp"

namespace g1_orchestration
{

/**
 * @brief Turns a target named in words ("dustbin", "O12", "kitchen") into a reachable pose
 * facing it, for NavigateToPose.
 */
class ResolveTarget : public ServiceLeaf
{
public:
    ResolveTarget(const std::string& name, const BT::NodeConfig& config, RosContext context);
    static BT::PortsList providedPorts();
    BT::NodeStatus       call() override;
};

/**
 * @brief Turns in place to a map-frame heading with Nav2's spin behavior.
 *
 * The spin is relative, so the robot's heading is read from TF when the goal is sent: after a
 * NavigateToPose the robot can stand up to 0.5 rad off the goal's yaw.
 */
class TurnTo : public RosActionNode<nav2_msgs::action::Spin>
{
public:
    TurnTo(const std::string& name, const BT::NodeConfig& config, RosContext context);
    static BT::PortsList providedPorts();

protected:
    bool           fillGoal(Goal& goal) override;
    BT::NodeStatus judgeResult(const WrappedResult& result) override;
};

}  // namespace g1_orchestration

#endif  // G1_ORCHESTRATION__SKILLS__WORLD_MODEL_LEAVES_HPP_
