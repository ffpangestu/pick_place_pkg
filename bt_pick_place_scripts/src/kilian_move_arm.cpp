#include "bt_pick_place_scripts/kilian_move_arm.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"
#include <rclcpp/rclcpp.hpp>

bool KilianMoveArm::setGoal(RosActionNode::Goal& goal) 
{
    // 1. Lese die Werte aus der XML (bzw. dem Blackboard)
    goal.x = getInput<double>("x").value();
    goal.y = getInput<double>("y").value();
    goal.z = getInput<double>("z").value();
    goal.rx = getInput<double>("rx").value();
    goal.ry = getInput<double>("ry").value();
    goal.rz = getInput<double>("rz").value();
    goal.cartesian = getInput<bool>("cartesian").value();

    // 2. Gebe 'true' zurück, um das Goal an den ROS 2 Server zu senden
    return true; 
}

NodeStatus KilianMoveArm::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");
              
              setOutput("ret_val", wr.result->ret_val);
              setOutput("planning_time", wr.result->planning_time);
              setOutput("traj_length", wr.result->traj_length);
              setOutput("waypoints", wr.result->waypoints);
              setOutput("exec_duration", wr.result->exec_duration);

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus KilianMoveArm::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void KilianMoveArm::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class KilianMoveArm will self register with name  "KilianMoveArm".
CreateRosNodePlugin(KilianMoveArm, "KilianMoveArm");
