#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "aruco_pose/action/get_aruco_pose.hpp"
#include "bt_composer/pose_conversion.hpp"

using namespace BT;

// DetectAruco: trigger one ArUco detection on the latest camera image. Report Section 3.5.1.
class DetectAruco : public RosActionNode<aruco_pose::action::GetArucoPose>
{
public:
  DetectAruco(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<aruco_pose::action::GetArucoPose>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
  return providedBasicPorts({
      OutputPort<std::vector<int32_t>>("ids", "Detected marker IDs"),
      OutputPort<std::vector<geometry_msgs::msg::PoseStamped>>("poses", "Marker poses in the camera frame")
    });
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};