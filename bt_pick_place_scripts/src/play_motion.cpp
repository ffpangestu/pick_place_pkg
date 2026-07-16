#include "bt_pick_place_scripts/play_motion.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool PlayMotion::setGoal(RosActionNode::Goal& goal)
{
  auto move_name = getInput<std::string>("move_name");

  goal.motion_name = move_name.value();
  goal.skip_planning = false;

  return true;
}

NodeStatus PlayMotion::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus PlayMotion::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void PlayMotion::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class PlayMotion will self register with name  "PlayMotion".
CreateRosNodePlugin(PlayMotion, "PlayMotion");
