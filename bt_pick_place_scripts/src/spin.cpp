#include "bt_pick_place_scripts/spin.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool Spin::setGoal(RosActionNode::Goal& goal)
{
  auto target_yaw = getInput<double>("target_yaw");
  auto duration = getInput<double>("duration");
  goal.target_yaw = target_yaw.value();
  goal.time_allowance.sec = duration.value();

  return true;
}

NodeStatus Spin::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus Spin::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void Spin::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class Spin will self register with name  "Spin".
CreateRosNodePlugin(Spin, "Spin");
