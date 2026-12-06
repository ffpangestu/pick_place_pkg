#pragma once

#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "bt_composer/pose_conversion.hpp"

// StepTowardPose: intermediate goal at most step_distance along the line robot -> goal, facing
// along it, or the goal itself if it is closer. Report Section 4.4 (ApproachArucoStepwise).
// Robot and goal are taken in the same, current map frame, so a map error shifts both alike.
// FAILURE if the goal is missing or a transform is not available.
class StepTowardPose : public BT::SyncActionNode
{
public:
  StepTowardPose(const std::string& name, const BT::NodeConfig& config,
                 const BT::RosNodeParams& params);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};
