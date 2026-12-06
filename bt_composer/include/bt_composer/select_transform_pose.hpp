#pragma once

#include <behaviortree_ros2/bt_service_node.hpp>
#include "aruco_pose/srv/select_transform.hpp"
#include "bt_composer/pose_conversion.hpp"


using namespace BT;

// SelectTransformPose: select the nearest detection with target_id, apply the offset and
// transform it into target_frame_id (service select_transform_pose). Report Section 3.5.2.
// FAILURE if the ID is not detected or the transform is not available.
class SelectTransformPose : public RosServiceNode<aruco_pose::srv::SelectTransform>
{
public:
  explicit SelectTransformPose(const std::string& name, const NodeConfig& conf,
                          const RosNodeParams& params)
    : RosServiceNode<aruco_pose::srv::SelectTransform>(name, conf, params)
  {}

  static PortsList providedPorts()
  {
    return providedBasicPorts({
      InputPort<std::vector<int32_t>>("ids", "Detected marker IDs (DetectAruco)"),
      InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("poses", "Marker poses (DetectAruco)"),
      InputPort<int32_t>("target_id", "ArUco ID to select"),
      InputPort<std::string>("target_frame_id", "Frame of the output pose"),
      InputPort<geometry_msgs::msg::Pose>("offset",
        "Optional offset (e.g. from another BT Node, or 'x;y;z' or 'x;y;z;roll;pitch;yaw'). "
        "Position in the marker frame, rotation relative to the resulting pose. "
        "If set, offset_x/y/z and offset_roll/pitch/yaw are ignored."),
      InputPort<float>("offset_x", 0.0, "Position offset in the marker frame (m)"),
      InputPort<float>("offset_y", 0.0, "Position offset in the marker frame (m)"),
      InputPort<float>("offset_z", 0.0, "Position offset in the marker frame (m)"),
      InputPort<float>("offset_roll", 0.0, "Rotation offset about x (rad)"),
      InputPort<float>("offset_pitch", 0.0, "Rotation offset about y (rad)"),
      InputPort<float>("offset_yaw", 0.0, "Rotation offset about z (rad)"),
      InputPort<std::string>("orientation_mode", "grasp",
        "grasp: TCP facing down (arm), marker: marker orientation, "
        "planar: yaw only with z = 0 (for NavigateToPose). The rotation offset is applied last."),
      OutputPort<geometry_msgs::msg::PoseStamped>("pose", "Selected pose in target_frame_id")
    });
  }

  bool setRequest(Request::SharedPtr& request) override;

  NodeStatus onResponseReceived(const Response::SharedPtr& response) override;

  virtual NodeStatus onFailure(ServiceNodeErrorCode error) override;

private:
  std::string service_suffix_;
};