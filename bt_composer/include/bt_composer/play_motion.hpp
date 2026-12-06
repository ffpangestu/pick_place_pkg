#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "play_motion2_msgs/action/play_motion2.hpp"

using namespace BT;

// PlayMotion: execute a predefined PlayMotion2 motion. Report Section 3.3.3.
class PlayMotion : public RosActionNode<play_motion2_msgs::action::PlayMotion2>
{
public:
  PlayMotion(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<play_motion2_msgs::action::PlayMotion2>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({ InputPort<std::string>("move_name", "PlayMotion2 motion, e.g. home, prepare_grasp") });
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};
