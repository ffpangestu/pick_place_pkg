#include "bt_composer/is_pose_within_tolerance.hpp"
#include "behaviortree_cpp/bt_factory.h"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <cmath>
#include <iostream>

IsPoseWithinTolerance::IsPoseWithinTolerance(const std::string& name, const BT::NodeConfig& config)
  : BT::ConditionNode(name, config)
{}

BT::PortsList IsPoseWithinTolerance::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>(
        "pose", "Goal pose in the robot base frame (e.g. base_footprint)"),
    BT::InputPort<double>("xy_tolerance", 0.25, "Allowed distance to the goal (m)"),
    BT::InputPort<double>("yaw_tolerance", 0.25, "Allowed heading difference to the goal (rad)")
  };
}

BT::NodeStatus IsPoseWithinTolerance::tick()
{
  auto pose = getInput<geometry_msgs::msg::PoseStamped>("pose");
  if (!pose)
  {
    std::cout << name() << ": missing input 'pose': " << pose.error() << std::endl;
    return BT::NodeStatus::FAILURE;
  }
  // value_or: the ports may point to blackboard entries that are not set
  const double xy_tolerance = getInput<double>("xy_tolerance").value_or(0.25);
  const double yaw_tolerance = getInput<double>("yaw_tolerance").value_or(0.25);

  const auto& p = pose.value().pose.position;
  const auto& o = pose.value().pose.orientation;
  const double distance = std::hypot(p.x, p.y);

  tf2::Quaternion q(o.x, o.y, o.z, o.w);
  q.normalize();
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

  const bool reached = distance <= xy_tolerance && std::abs(yaw) <= yaw_tolerance;

  std::cout << name() << ": goal seen from the robot (" << pose.value().header.frame_id
            << "): x = " << p.x << " m, y = " << p.y << " m, distance = " << distance
            << " m, yaw = " << yaw << " rad -> " << (reached ? "reached" : "not reached")
            << std::endl;

  return reached ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// Guarded like the CreateRosNodePlugin macro: registers the BT Node only when built as a
// plugin (BT_PLUGIN_EXPORT), so the file can also be linked statically.
#ifdef BT_PLUGIN_EXPORT
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<IsPoseWithinTolerance>("IsPoseWithinTolerance");
}
#endif
