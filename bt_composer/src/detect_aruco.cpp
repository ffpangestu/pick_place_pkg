#include "bt_composer/detect_aruco.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool DetectAruco::setGoal(RosActionNode::Goal& /*goal*/)
{
  // The goal of GetArucoPose is empty: it only triggers one detection.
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
  std::string ids_str = "[";
  for (size_t i = 0; i < wr.result->ids.size(); ++i) {
      ids_str += std::to_string(wr.result->ids[i]);
      if (i + 1 < wr.result->ids.size()) {
          ids_str += ", ";
      }
  }
  ids_str += "]";

  RCLCPP_INFO(logger(), "%s: Detected ArUco IDs: %s", name().c_str(), ids_str.c_str());
  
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

// Plugin registration: registers the class DetectAruco as "DetectAruco".
CreateRosNodePlugin(DetectAruco, "DetectAruco");