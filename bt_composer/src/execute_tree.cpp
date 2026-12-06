#include "bt_composer/execute_tree.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool ExecuteTree::setGoal(RosActionNode::Goal& goal)
{
  auto tree_id = getInput<std::string>("tree_id");
  if (!tree_id || tree_id.value().empty())
  {
    RCLCPP_ERROR(logger(), "%s: missing input 'tree_id'", name().c_str());
    return false;
  }

  goal.target_tree = tree_id.value();
  goal.payload = getInput<std::string>("payload").value_or("");
  return true;
}

NodeStatus ExecuteTree::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  if (!wr.result)
  {
    return NodeStatus::FAILURE;
  }

  setOutput("return_message", wr.result->return_message);
  RCLCPP_INFO(logger(), "%s: tree finished: %s", name().c_str(),
              wr.result->return_message.c_str());

  return wr.result->node_status.status == btcpp_ros2_interfaces::msg::NodeStatus::SUCCESS ?
           NodeStatus::SUCCESS :
           NodeStatus::FAILURE;
}

NodeStatus ExecuteTree::onFeedback(const std::shared_ptr<const Feedback> /*feedback*/)
{
  // The sub-tree is still running
  return NodeStatus::RUNNING;
}

NodeStatus ExecuteTree::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void ExecuteTree::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration: registers the class ExecuteTree as "ExecuteTree".
CreateRosNodePlugin(ExecuteTree, "ExecuteTree");
