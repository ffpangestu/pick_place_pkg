#include "bt_composer/move_arm_cartesian.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"
#include <rclcpp/rclcpp.hpp>

bool MoveArmCartesian::setGoal(RosActionNode::Goal& goal)
{
  geometry_msgs::msg::Pose current_pose;
  getInput("current_eef_pose", current_pose);
  auto dx = getInput<double>("dx");
  auto dy = getInput<double>("dy");
  auto dz = getInput<double>("dz");
    
  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.push_back(current_pose);
  
  geometry_msgs::msg::Pose target_pose;
  target_pose = current_pose;
  target_pose.position.x += dx.value();
  target_pose.position.y += dy.value();
  target_pose.position.z += dz.value();
  waypoints.push_back(target_pose);

  const double eef_step = 0.01;
  const double jump_threshold = 0.0; 
  moveit_msgs::msg::RobotTrajectory trajectory;
  double fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
  // The trajectory is only executed if at least 95% of the requested path could be planned.
  constexpr double kMinFraction = 0.95;
  if (fraction < kMinFraction) {
    RCLCPP_WARN(moveit_node_->get_logger(), "Cartesian path only %.1f%% achieved (minimum %.0f%%)",
                fraction * 100.0, kMinFraction * 100.0);
    return false;  
  }
  
  setOutput("current_eef_pose", target_pose);
  goal.trajectory = trajectory.joint_trajectory;
  return true;
}

NodeStatus MoveArmCartesian::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus MoveArmCartesian::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void MoveArmCartesian::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration: registers the class MoveArmCartesian as "MoveArmCartesian".
CreateRosNodePlugin(MoveArmCartesian, "MoveArmCartesian");
