#include "bt_composer/move_torso.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool MoveTorso::setGoal(RosActionNode::Goal& goal)
{
  auto height = getInput<double>("height");

  goal.trajectory.joint_names = {"torso_lift_joint"};

  auto point = trajectory_msgs::msg::JointTrajectoryPoint();
  point.positions = {height.value()};
  point.time_from_start.sec = 2;

  goal.trajectory.points = {point};

  return true;
}

NodeStatus MoveTorso::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus MoveTorso::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void MoveTorso::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class MoveTorso will self register with name  "MoveTorso".
CreateRosNodePlugin(MoveTorso, "MoveTorso");
