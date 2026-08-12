#include "bt_pick_place_scripts/select_transform_pose.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool SelectTransformPose::setRequest(Request::SharedPtr& request)
{
  getInput("ids", request->ids);
  getInput("poses", request->poses);
  getInput("id", request->id);
  getInput("offset_x", request->offset_x);
  getInput("offset_y", request->offset_y);
  getInput("offset_z", request->offset_z);
  return true;
}

BT::NodeStatus SelectTransformPose::onResponseReceived(const Response::SharedPtr& response)
{
  if(response->success)
  {
    RCLCPP_INFO(logger(), "select_transform_pose service succeeded.");
    setOutput("pose", response->pose);
    return BT::NodeStatus::SUCCESS;
  }
  else
  {
    RCLCPP_INFO(logger(), "select_transform_pose service failed: %s", response->message.c_str());
    return BT::NodeStatus::FAILURE;
  }
}

BT::NodeStatus SelectTransformPose::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "Error: %d", error);
  return BT::NodeStatus::FAILURE;
}

// Plugin registration.
// The class SelectTransformPose will self register with name  "SelectTransformPose".
CreateRosNodePlugin(SelectTransformPose, "SelectTransformPose");