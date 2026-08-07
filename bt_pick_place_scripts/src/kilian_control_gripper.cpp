#include "bt_pick_place_scripts/kilian_control_gripper.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"
#include <rclcpp/rclcpp.hpp>

bool KilianControlGripper::setGoal(RosActionNode::Goal& goal)
{
  goal.target_percent = getInput<float_t>("target_percent").value();
  return true;
}

NodeStatus KilianControlGripper::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  setOutput<bool>("success", true);
  setOutput<float_t>("final_position", getInput<float_t>("target_percent").value());
  setOutput<bool>("object_grasped", true);
               
  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus KilianControlGripper::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void KilianControlGripper::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class MoveArmCartesian will self register with name  "MoveArmCartesian".
CreateRosNodePlugin(KilianControlGripper, "KilianControlGripper");
