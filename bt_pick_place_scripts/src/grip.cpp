#include "bt_pick_place_scripts/grip.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool Grip::setGoal(RosActionNode::Goal& goal)
{
  auto opening = getInput<double>("opening");
  double joint_input = 0.04*opening.value()/100;

  goal.trajectory.joint_names = {"gripper_left_finger_joint", "gripper_right_finger_joint"};

  auto point = trajectory_msgs::msg::JointTrajectoryPoint();
  point.positions = {joint_input, joint_input};
  point.time_from_start.sec = 2;

  goal.trajectory.points = {point};

  return true;
}

NodeStatus Grip::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus Grip::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void Grip::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class Grip will self register with name  "Grip".
CreateRosNodePlugin(Grip, "Grip");
