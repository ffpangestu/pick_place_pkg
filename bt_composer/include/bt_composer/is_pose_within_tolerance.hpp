#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "bt_composer/pose_conversion.hpp"

// IsPoseWithinTolerance: condition, does the robot stand at the goal? Report Section 4.4.
// The goal is given in the robot base frame, so the check does not depend on the localisation.
class IsPoseWithinTolerance : public BT::ConditionNode
{
public:
  IsPoseWithinTolerance(const std::string& name, const BT::NodeConfig& config);

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts();
};
