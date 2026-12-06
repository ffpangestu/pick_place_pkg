#include "bt_composer/move_arm_point_to_point.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


bool MoveArmPointToPoint::setGoal(RosActionNode::Goal& goal)
{
  geometry_msgs::msg::PoseStamped target_pose;

  if (auto stamped = getInput<geometry_msgs::msg::PoseStamped>("target_pose"))
  {
    // Goal from another BT Node (e.g. SelectTransformPose)
    target_pose = stamped.value();
    const std::string planning_frame = move_group_->getPlanningFrame();
    if (!target_pose.header.frame_id.empty() && target_pose.header.frame_id != planning_frame)
    {
      RCLCPP_ERROR(logger(), "%s: target_pose is in frame '%s' but the planning frame is '%s'. "
                   "Transform it first (SelectTransformPose target_frame_id).",
                   name().c_str(), target_pose.header.frame_id.c_str(), planning_frame.c_str());
      return false;
    }
    target_pose.header.frame_id = planning_frame;
  }
  else
  {
    // Goal given as a point with orientation in the planning frame
    auto x = getInput<double>("x");
    auto y = getInput<double>("y");
    auto z = getInput<double>("z");
    auto roll = getInput<double>("roll");
    auto pitch = getInput<double>("pitch");
    auto yaw = getInput<double>("yaw");
    if (!x || !y || !z || !roll || !pitch || !yaw)
    {
      RCLCPP_ERROR(logger(), "%s: neither target_pose nor x/y/z/roll/pitch/yaw are set",
                   name().c_str());
      return false;
    }

    target_pose.header.frame_id = move_group_->getPlanningFrame();
    target_pose.pose.position.x = x.value();
    target_pose.pose.position.y = y.value();
    target_pose.pose.position.z = z.value();

    tf2::Quaternion q;
    q.setRPY(roll.value(), pitch.value(), yaw.value());
    target_pose.pose.orientation = tf2::toMsg(q);
  }

  move_group_->setPoseTarget(target_pose);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  if (!success) {
    return false;  
  }

  setOutput("current_eef_pose", target_pose.pose);
  goal.trajectory = plan.trajectory_.joint_trajectory;
  return true;
}

NodeStatus MoveArmPointToPoint::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus MoveArmPointToPoint::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void MoveArmPointToPoint::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration: registers the class MoveArmPointToPoint as "MoveArmPointToPoint".
CreateRosNodePlugin(MoveArmPointToPoint, "MoveArmPointToPoint");
