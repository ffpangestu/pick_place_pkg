#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"

using namespace BT;

// Grip: move both finger joints to x = (d_max / 2) * (opening% / 100), without a planner.
// Report Sections 3.3.4 and 3.4: the same node drives the TIAGo and the fin-ray gripper,
// only max_opening (d_max) differs. SUCCESS once executed (no grasp detection).
class Grip : public RosActionNode<control_msgs::action::FollowJointTrajectory>
{
public:
  // d_max of the original TIAGo gripper in metres (0.04 m per finger)
  static constexpr double kDefaultMaxOpening = 0.08;

  Grip(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
    : RosActionNode<control_msgs::action::FollowJointTrajectory>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      InputPort<double>("opening", "Gripper opening in percent (0 = closed, 100 = fully open)"),
      InputPort<double>("max_opening", kDefaultMaxOpening,
                        "Maximum opening d_max in metres (both fingers combined)")
    });
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};
