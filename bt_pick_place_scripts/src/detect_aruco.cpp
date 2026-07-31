#include "bt_pick_place_scripts/detect_aruco.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool DetectAruco::setGoal(RosActionNode::Goal& goal)
{
  return true;
}

NodeStatus DetectAruco::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  if (!wr.result)
  {
    return NodeStatus::FAILURE;
  }

  auto ok = setOutput("ids", wr.result->ids);
  if (!ok)
  {
    RCLCPP_ERROR(logger(), "%s: failed to set output 'ids': %s",
                 name().c_str(), ok.error().c_str());
    return NodeStatus::FAILURE;
  }

  setOutput("poses", wr.result->poses);

  return NodeStatus::SUCCESS;
}

NodeStatus DetectAruco::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void DetectAruco::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class DetectAruco will self register with name  "DetectAruco".
CreateRosNodePlugin(DetectAruco, "DetectAruco");