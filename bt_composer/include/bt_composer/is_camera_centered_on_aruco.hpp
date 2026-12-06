#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "bt_composer/pose_conversion.hpp"

// IsCameraCenteredOnAruco: condition, does the optical axis point at the marker?
// Report Section 3.5.4. SUCCESS if |atan2(x, z)| <= tolerance_h and |atan2(y, z)| <= tolerance_v
// for the marker centre in the camera optical frame.
// Default 0.05 rad: the band (0.1 rad) is wider than the smallest base correction
// (about 0.08 rad, the base coasts after Spin), so the correction loop always lands in it.
class IsCameraCenteredOnAruco : public BT::ConditionNode
{
public:
  IsCameraCenteredOnAruco(const std::string& name, const BT::NodeConfig& config);

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts();
};
