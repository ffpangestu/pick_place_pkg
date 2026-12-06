#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "nav2_msgs/action/spin.hpp"

using namespace BT;

// Spin: rotate the base with the Nav2 Spin behaviour (odometry feedback). Report Section 3.5.3.
// SUCCESS is reported while the base still coasts (about 50 % overshoot in simulation).
class Spin : public RosActionNode<nav2_msgs::action::Spin>
{
public:
  Spin(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<nav2_msgs::action::Spin>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({ InputPort<double>("target_yaw", "Relative rotation (rad, > 0 counter-clockwise)"),
                                InputPort<double>("duration", "Time allowance (s)") });
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};
