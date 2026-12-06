#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "btcpp_ros2_interfaces/action/execute_tree.hpp"

using namespace BT;

// ExecuteTree: execute a tree on a bt_composer server (action ExecuteTree). Report Section 3.7.
// The server runs one tree at a time: point action_name at a different server than the one
// running the calling tree. The tree parameters come from the payload, not from this node.
class ExecuteTree : public RosActionNode<btcpp_ros2_interfaces::action::ExecuteTree>
{
public:
  ExecuteTree(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<btcpp_ros2_interfaces::action::ExecuteTree>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      InputPort<std::string>("tree_id", "ID of the behaviour tree to execute"),
      InputPort<std::string>("payload", "", "Optional payload passed to the server"),
      OutputPort<std::string>("return_message", "Result message of the executed tree")
    });
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};
