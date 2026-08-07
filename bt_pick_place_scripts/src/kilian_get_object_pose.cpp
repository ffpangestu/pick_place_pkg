#include "bt_pick_place_scripts/kilian_get_object_pose.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"
#include <rclcpp/rclcpp.hpp>

bool KilianGetObjectPose::setGoal(RosActionNode::Goal& goal)
{
  return true;
}

NodeStatus KilianGetObjectPose::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

              setOutput<geometry_msgs::msg::PoseStamped>("object_pose", wr.result->object_pose);
              setOutput<std::string>("message", wr.result->message);
              setOutput<bool>("success", true);

  // return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  return NodeStatus::SUCCESS;
}

NodeStatus KilianGetObjectPose::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  // return NodeStatus::FAILURE;
  return NodeStatus::SUCCESS;

}

void KilianGetObjectPose::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class KilianGetObjectPose will self register with name  "KilianGetObjectPose".
CreateRosNodePlugin(KilianGetObjectPose, "KilianGetObjectPose");
