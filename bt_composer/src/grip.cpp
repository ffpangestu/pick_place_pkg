#include "bt_composer/grip.hpp"

#include <algorithm>

#include "behaviortree_ros2/plugins.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

bool Grip::setGoal(RosActionNode::Goal& goal)
{
  auto opening = getInput<double>("opening");
  auto max_opening = getInput<double>("max_opening");
  if (!opening || !max_opening)
  {
    RCLCPP_ERROR(logger(), "%s: missing input 'opening' or 'max_opening'", name().c_str());
    return false;
  }
  if (max_opening.value() <= 0.0)
  {
    RCLCPP_ERROR(logger(), "%s: 'max_opening' must be > 0 (got %.3f)", name().c_str(),
                 max_opening.value());
    return false;
  }

  // Keep the target inside the physical range of the gripper
  const double opening_pct = std::clamp(opening.value(), 0.0, 100.0);
  if (opening_pct != opening.value())
  {
    RCLCPP_WARN(logger(), "%s: opening %.1f %% clamped to %.1f %%", name().c_str(),
                opening.value(), opening_pct);
  }

  // x = (d_max / 2) * (opening% / 100), applied to each finger joint
  const double joint_position = (max_opening.value() / 2.0) * (opening_pct / 100.0);

  goal.trajectory.joint_names = { "gripper_left_finger_joint", "gripper_right_finger_joint" };

  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = { joint_position, joint_position };
  point.time_from_start.sec = 2;

  goal.trajectory.points = { point };
  return true;
}

NodeStatus Grip::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus Grip::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void Grip::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration: registers the class Grip as "Grip".
CreateRosNodePlugin(Grip, "Grip");
