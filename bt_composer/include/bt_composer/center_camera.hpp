#pragma once

#include "behaviortree_cpp/action_node.h"
#include "bt_composer/pose_conversion.hpp"

// CenterCamera: compute the base rotation and head tilt that centre the camera on a target;
// the tree executes them with Spin and MoveHead (pan 0). Report Section 3.5.4.
// Give pose in torso_lift_link, so the result does not depend on the head or torso position.
class CenterCamera : public BT::SyncActionNode
{
public:
  CenterCamera(const std::string& name, const BT::NodeConfig& config);

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts();

private:
  // Head tilt axis (head_2_joint) in torso_lift_link at head pan 0, from the TIAGo URDF:
  // head_1_joint at x = 0.182, head_2_joint at (0.005, 0, 0.098) from head_1_link.
  static constexpr double kTiltAxisX = 0.187;  // m
  static constexpr double kTiltAxisZ = 0.098;  // m
};
