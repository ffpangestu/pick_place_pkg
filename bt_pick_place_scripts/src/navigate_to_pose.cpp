#include "bt_pick_place_scripts/navigate_to_pose.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool NavigateToPose::setGoal(RosActionNode::Goal& goal)
{
  auto x = getInput<double>("x");
  auto y = getInput<double>("y");
  goal.pose.pose.position.x = x.value();
  goal.pose.pose.position.y = y.value();
  goal.pose.header.frame_id = "map";
  return true;
}

NodeStatus NavigateToPose::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus NavigateToPose::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void NavigateToPose::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class NavigateToPose will self register with name  "NavigateToPose".
CreateRosNodePlugin(NavigateToPose, "NavigateToPose");
