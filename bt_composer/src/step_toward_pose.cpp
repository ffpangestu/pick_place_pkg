#include "bt_composer/step_toward_pose.hpp"

#include "behaviortree_ros2/plugins.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <chrono>
#include <cmath>

StepTowardPose::StepTowardPose(const std::string& name, const BT::NodeConfig& config,
                               const BT::RosNodeParams& params)
  : BT::SyncActionNode(name, config)
{
  node_ = params.nh.lock();
  if (!node_)
  {
    throw BT::RuntimeError(name, ": the ROS node is not available");
  }
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  // spin_thread = true: the listener receives /tf on its own thread, independent of the
  // ticking of the tree
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, true);
}

BT::PortsList StepTowardPose::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Goal pose (e.g. result_pose)"),
    BT::InputPort<double>("step_distance", 1.0, "Maximum length of one step (m)"),
    BT::InputPort<std::string>("global_frame", "map", "Frame of step_pose (Nav2 global frame)"),
    BT::InputPort<std::string>("robot_frame", "base_footprint", "Robot base frame"),
    BT::OutputPort<geometry_msgs::msg::PoseStamped>("step_pose", "Next goal for NavigateToPose"),
    BT::OutputPort<double>("remaining", "Distance robot -> goal before the step (m)"),
    BT::OutputPort<bool>("is_final", "True if step_pose is the goal itself")
  };
}

BT::NodeStatus StepTowardPose::tick()
{
  auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
  if (!goal)
  {
    RCLCPP_ERROR(node_->get_logger(), "%s: missing input 'goal': %s", name().c_str(),
                 goal.error().c_str());
    return BT::NodeStatus::FAILURE;
  }
  // value_or: the ports may point to blackboard entries that are not set
  const double step_distance = getInput<double>("step_distance").value_or(1.0);
  const std::string global_frame = getInput<std::string>("global_frame").value_or("map");
  const std::string robot_frame =
      getInput<std::string>("robot_frame").value_or("base_footprint");
  if (step_distance <= 0.0)
  {
    RCLCPP_ERROR(node_->get_logger(), "%s: step_distance must be > 0", name().c_str());
    return BT::NodeStatus::FAILURE;
  }

  // Latest available transforms (TimePointZero): the goal was computed just before, and
  // the robot stands still while the step is computed.
  geometry_msgs::msg::PoseStamped goal_global;
  geometry_msgs::msg::TransformStamped robot_tf;
  try
  {
    const auto timeout = tf2::durationFromSec(1.0);
    if (goal.value().header.frame_id == global_frame)
    {
      goal_global = goal.value();
    }
    else
    {
      const auto goal_tf = tf_buffer_->lookupTransform(
          global_frame, goal.value().header.frame_id, tf2::TimePointZero, timeout);
      tf2::doTransform(goal.value(), goal_global, goal_tf);
    }
    robot_tf = tf_buffer_->lookupTransform(global_frame, robot_frame, tf2::TimePointZero,
                                           timeout);
  }
  catch (const tf2::TransformException& ex)
  {
    RCLCPP_ERROR(node_->get_logger(), "%s: transform failed: %s", name().c_str(), ex.what());
    return BT::NodeStatus::FAILURE;
  }

  const double rx = robot_tf.transform.translation.x;
  const double ry = robot_tf.transform.translation.y;
  const double dx = goal_global.pose.position.x - rx;
  const double dy = goal_global.pose.position.y - ry;
  const double remaining = std::hypot(dx, dy);

  geometry_msgs::msg::PoseStamped step;
  step.header.frame_id = global_frame;
  step.header.stamp = node_->now();
  const bool is_final = remaining <= step_distance;
  if (is_final)
  {
    // Last step: the goal itself, with its own orientation
    step.pose = goal_global.pose;
  }
  else
  {
    // Intermediate step: step_distance along the line, facing along it
    const double heading = std::atan2(dy, dx);
    step.pose.position.x = rx + step_distance * std::cos(heading);
    step.pose.position.y = ry + step_distance * std::sin(heading);
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, heading);
    step.pose.orientation = tf2::toMsg(q);
  }
  step.pose.position.z = 0.0;

  RCLCPP_INFO(node_->get_logger(),
              "%s: robot (%.2f, %.2f), goal (%.2f, %.2f), remaining %.2f m -> %s step to "
              "(%.2f, %.2f)",
              name().c_str(), rx, ry, goal_global.pose.position.x,
              goal_global.pose.position.y, remaining, is_final ? "final" : "intermediate",
              step.pose.position.x, step.pose.position.y);

  setOutput("step_pose", step);
  setOutput("remaining", remaining);
  setOutput("is_final", is_final);
  return BT::NodeStatus::SUCCESS;
}

// Guarded like the CreateRosNodePlugin macro: registers the BT Node only when built as a
// plugin (BT_PLUGIN_EXPORT), so the file can also be linked statically.
#ifdef BT_PLUGIN_EXPORT
BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<StepTowardPose>("StepTowardPose", params);
}
#endif
