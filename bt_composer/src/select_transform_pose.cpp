#include "bt_composer/select_transform_pose.hpp"
#include "behaviortree_ros2/plugins.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

bool SelectTransformPose::setRequest(Request::SharedPtr& request)
{
  getInput("ids", request->ids);
  getInput("poses", request->poses);
  getInput("target_id", request->target_id);
  getInput("target_frame_id", request->target_frame_id);

  if (auto offset = getInput<geometry_msgs::msg::Pose>("offset"))
  {
    // Offset given as a Pose message (marker frame)
    request->offset = offset.value();
  }
  else
  {
    getInput("offset_x", request->offset.position.x);
    getInput("offset_y", request->offset.position.y);
    getInput("offset_z", request->offset.position.z);

    float roll = 0.0, pitch = 0.0, yaw = 0.0;
    getInput("offset_roll", roll);
    getInput("offset_pitch", pitch);
    getInput("offset_yaw", yaw);
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    request->offset.orientation = tf2::toMsg(q);
  }
  getInput("orientation_mode", request->orientation_mode);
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

// Plugin registration: registers the class SelectTransformPose as "SelectTransformPose".
CreateRosNodePlugin(SelectTransformPose, "SelectTransformPose");