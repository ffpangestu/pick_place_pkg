#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

#include <string>
#include "bt_composer/pose_conversion.hpp"

using namespace BT;

// NavigateToPose: send one goal to Nav2 navigate_to_pose. Report Section 3.6.
// Waypoint following = one NavigateToPose per waypoint.
class NavigateToPose : public RosActionNode<nav2_msgs::action::NavigateToPose>
{
public:
  NavigateToPose(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<nav2_msgs::action::NavigateToPose>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({ InputPort<geometry_msgs::msg::PoseStamped>(
        "pose", "Goal pose (e.g. output of SelectTransformPose); empty frame_id = map") });
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};
