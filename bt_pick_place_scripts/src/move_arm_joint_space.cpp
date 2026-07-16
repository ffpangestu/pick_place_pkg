#include "bt_pick_place_scripts/move_arm_joint_space.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


bool MoveArmJointSpace::setGoal(RosActionNode::Goal& goal)
{
  geometry_msgs::msg::Pose current_pose;
  getInput("current_eef_pose", current_pose);
  auto x = getInput<double>("x");
  auto y = getInput<double>("y");
  auto z = getInput<double>("z");
  auto roll = getInput<double>("roll");
  auto pitch = getInput<double>("pitch");
  auto yaw = getInput<double>("yaw");

  geometry_msgs::msg::Pose target_pose;
  target_pose.position.x = x.value();
  target_pose.position.y = y.value();
  target_pose.position.z = z.value();

  tf2::Quaternion q;
  q.setRPY(roll.value(), pitch.value(), yaw.value());
  target_pose.orientation = tf2::toMsg(q);
  
  move_group_->setPoseTarget(target_pose);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  if (!success) {
    return false;  
  }

  setOutput("current_eef_pose", target_pose);
  goal.trajectory = plan.trajectory_.joint_trajectory;
  return true;
}

NodeStatus MoveArmJointSpace::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus MoveArmJointSpace::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void MoveArmJointSpace::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class MoveArmJointSpace will self register with name  "MoveArmJointSpace".
CreateRosNodePlugin(MoveArmJointSpace, "MoveArmJointSpace");
