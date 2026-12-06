#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"

using namespace BT;

// MoveHead: move the head to a pan/tilt position (joint motion, 2 s, no planner).
// Report Section 3.5.3.
class MoveHead : public RosActionNode<control_msgs::action::FollowJointTrajectory>
{
public:
  MoveHead(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<control_msgs::action::FollowJointTrajectory>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({ InputPort<double>("pan", "Head pan, head_1_joint (rad)"),
                                InputPort<double>("tilt", "Head tilt, head_2_joint (rad, > 0 up)") });
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};
