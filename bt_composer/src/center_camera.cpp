#include "bt_composer/center_camera.hpp"
#include "behaviortree_cpp/bt_factory.h"

#include <algorithm>
#include <cmath>
#include <iostream>

CenterCamera::CenterCamera(const std::string& name, const BT::NodeConfig& config)
  : BT::SyncActionNode(name, config)
{}

BT::PortsList CenterCamera::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>(
        "pose", "Target in torso_lift_link (x forward, z up)"),
    BT::InputPort<double>("tilt_min", -1.0, "Lower limit of the head tilt (rad)"),
    BT::InputPort<double>("tilt_max", 0.75, "Upper limit of the head tilt (rad)"),
    BT::OutputPort<double>("spin_yaw", "Relative base rotation for the Spin BT Node (rad)"),
    BT::OutputPort<double>("tilt", "Head tilt for the MoveHead BT Node (rad)")
  };
}

BT::NodeStatus CenterCamera::tick()
{
  auto pose = getInput<geometry_msgs::msg::PoseStamped>("pose");
  if (!pose)
  {
    std::cout << name() << ": missing input 'pose': " << pose.error() << std::endl;
    return BT::NodeStatus::FAILURE;
  }
  const double tilt_min = getInput<double>("tilt_min").value();
  const double tilt_max = getInput<double>("tilt_max").value();

  const auto& p = pose.value().pose.position;

  // Pan: done by the base. After the spin the target lies on the x axis of the frame.
  const double spin_yaw = std::atan2(p.y, p.x);

  // Tilt: elevation of the target seen from the tilt axis (head pan = 0)
  const double distance = std::hypot(p.x, p.y) - kTiltAxisX;
  if (distance <= 0.0)
  {
    std::cout << name() << ": target is too close to the head (" << distance << " m)" << std::endl;
    return BT::NodeStatus::FAILURE;
  }
  const double tilt = std::clamp(std::atan2(p.z - kTiltAxisZ, distance), tilt_min, tilt_max);

  std::cout << name() << ": spin_yaw = " << spin_yaw << " rad, tilt = " << tilt << " rad"
            << std::endl;

  setOutput("spin_yaw", spin_yaw);
  setOutput("tilt", tilt);
  return BT::NodeStatus::SUCCESS;
}

// Guarded like the CreateRosNodePlugin macro: registers the BT Node only when built as a
// plugin (BT_PLUGIN_EXPORT), so the file can also be linked statically.
#ifdef BT_PLUGIN_EXPORT
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<CenterCamera>("CenterCamera");
}
#endif
