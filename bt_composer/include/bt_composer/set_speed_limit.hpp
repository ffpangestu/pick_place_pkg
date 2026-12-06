#pragma once

#include "behaviortree_ros2/bt_topic_pub_node.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"

using namespace BT;

// SetSpeedLimit: publish a Nav2 speed limit. Report Sections 3.6 and 4.4.
// The limit stays active until the next message; 0.0 removes it.
class SetSpeedLimit : public RosTopicPubNode<nav2_msgs::msg::SpeedLimit>
{
public:
  SetSpeedLimit(const std::string& name, const NodeConfig& conf,
                const RosNodeParams& params)
    : RosTopicPubNode<nav2_msgs::msg::SpeedLimit>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
        { InputPort<double>("speed_limit", 0.0,
                            "Maximum speed in m/s (or in % of the maximum if "
                            "percentage=true). 0.0 = no limit"),
          InputPort<bool>("percentage", false,
                          "true: speed_limit is a percentage of the maximum speed") });
  }

  bool setMessage(nav2_msgs::msg::SpeedLimit& msg) override;
};
