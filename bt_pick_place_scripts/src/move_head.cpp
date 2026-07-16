#include "bt_pick_place_scripts/move_head.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool MoveHead::setGoal(RosActionNode::Goal& goal)
{
  auto pan = getInput<double>("pan");
  auto tilt = getInput<double>("tilt");

  goal.trajectory.joint_names = {"head_1_joint", "head_2_joint"};

  auto point = trajectory_msgs::msg::JointTrajectoryPoint();
  point.positions = {pan.value(), tilt.value()};
  point.time_from_start.sec = 2;

  goal.trajectory.points = {point};

  return true;
}

NodeStatus MoveHead::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus MoveHead::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void MoveHead::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class MoveHead will self register with name  "MoveHead".
CreateRosNodePlugin(MoveHead, "MoveHead");
