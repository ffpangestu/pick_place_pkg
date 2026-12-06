#include "bt_composer/navigate_to_pose.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool NavigateToPose::setGoal(RosActionNode::Goal& goal)
{
  auto pose = getInput<geometry_msgs::msg::PoseStamped>("pose");
  if (!pose)
  {
    RCLCPP_ERROR(logger(), "%s: missing input 'pose': %s", name().c_str(),
                 pose.error().c_str());
    return false;
  }
  goal.pose = pose.value();
  if (goal.pose.header.frame_id.empty())
  {
    goal.pose.header.frame_id = "map";
  }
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

// Plugin registration: registers the class NavigateToPose as "NavigateToPose".
CreateRosNodePlugin(NavigateToPose, "NavigateToPose");
