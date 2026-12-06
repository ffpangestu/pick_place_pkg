#include "bt_composer/is_camera_centered_on_aruco.hpp"
#include "behaviortree_cpp/bt_factory.h"

#include <cmath>
#include <iostream>

IsCameraCenteredOnAruco::IsCameraCenteredOnAruco(const std::string& name,
                                                 const BT::NodeConfig& config)
  : BT::ConditionNode(name, config)
{}

BT::PortsList IsCameraCenteredOnAruco::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>(
        "pose", "Marker pose in the camera optical frame (x right, y down, z forward)"),
    BT::InputPort<double>("tolerance_h", 0.05, "Allowed horizontal angle to the marker (rad)"),
    BT::InputPort<double>("tolerance_v", 0.05, "Allowed vertical angle to the marker (rad)"),
    BT::OutputPort<double>("centering_error", "Angle between optical axis and marker (rad)"),
    BT::OutputPort<double>("centering_error_h", "Horizontal part, > 0: marker right (rad)"),
    BT::OutputPort<double>("centering_error_v", "Vertical part, > 0: marker below (rad)")
  };
}

BT::NodeStatus IsCameraCenteredOnAruco::tick()
{
  auto pose = getInput<geometry_msgs::msg::PoseStamped>("pose");
  if (!pose)
  {
    std::cout << name() << ": missing input 'pose': " << pose.error() << std::endl;
    return BT::NodeStatus::FAILURE;
  }
  // value_or: the ports may point to blackboard entries that are not set
  const double tolerance_h = getInput<double>("tolerance_h").value_or(0.05);
  const double tolerance_v = getInput<double>("tolerance_v").value_or(0.05);

  const auto& p = pose.value().pose.position;
  if (p.z <= 0.0)
  {
    std::cout << name() << ": marker is not in front of the camera (z = " << p.z
              << " m in " << pose.value().header.frame_id << ")" << std::endl;
    return BT::NodeStatus::FAILURE;
  }

  const double error_h = std::atan2(p.x, p.z);
  const double error_v = std::atan2(p.y, p.z);
  const double error = std::atan2(std::hypot(p.x, p.y), p.z);
  const bool centered = std::abs(error_h) <= tolerance_h && std::abs(error_v) <= tolerance_v;

  setOutput("centering_error", error);
  setOutput("centering_error_h", error_h);
  setOutput("centering_error_v", error_v);

  std::cout << name() << ": marker seen from the camera (" << pose.value().header.frame_id
            << ", distance " << p.z << " m): error_h = " << error_h << " rad (tol "
            << tolerance_h << "), error_v = " << error_v << " rad (tol " << tolerance_v
            << "), error = " << error << " rad -> " << (centered ? "centred" : "not centred")
            << std::endl;

  return centered ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// Guarded like the CreateRosNodePlugin macro: registers the BT Node only when built as a
// plugin (BT_PLUGIN_EXPORT), so the file can also be linked statically.
#ifdef BT_PLUGIN_EXPORT
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<IsCameraCenteredOnAruco>("IsCameraCenteredOnAruco");
}
#endif
