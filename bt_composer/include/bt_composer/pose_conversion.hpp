#pragma once

#include <behaviortree_cpp/basic_types.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <string>

// String conversions for Pose / PoseStamped ports, so poses can be written as literals in
// the XML.
//
// IMPORTANT: every BT Node header that uses a Pose or PoseStamped port must include this
// header. The specialisations are weak symbols shared by all plugin libraries: if one
// plugin instantiates the generic (throwing) convertFromString<Pose> instead, the dynamic
// linker may pick that one for all plugins ("can't find the template specialization").
namespace BT
{
// Pose: "x;y;z" (m) or "x;y;z;roll;pitch;yaw" (m, rad). The service uses the position
// as offset in the marker frame and the rotation relative to the resulting pose.
template <>
inline geometry_msgs::msg::Pose convertFromString(StringView str)
{
  auto parts = splitString(str, ';');
  if (parts.size() != 3 && parts.size() != 6)
  {
    throw RuntimeError("invalid Pose, expected 'x;y;z' or 'x;y;z;roll;pitch;yaw'");
  }
  geometry_msgs::msg::Pose pose;
  pose.position.x = convertFromString<double>(parts[0]);
  pose.position.y = convertFromString<double>(parts[1]);
  pose.position.z = convertFromString<double>(parts[2]);
  tf2::Quaternion q(0.0, 0.0, 0.0, 1.0);
  if (parts.size() == 6)
  {
    q.setRPY(convertFromString<double>(parts[3]), convertFromString<double>(parts[4]),
             convertFromString<double>(parts[5]));
  }
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

// PoseStamped (angles in rad, frame defaults to "map"):
//   "x;y;yaw"                       "frame_id;x;y;yaw"        (planar, e.g. for Nav2)
//   "x;y;z;roll;pitch;yaw"          "frame_id;x;y;z;roll;pitch;yaw"   (full pose)
template <>
inline geometry_msgs::msg::PoseStamped convertFromString(StringView str)
{
  auto parts = splitString(str, ';');
  const size_t n = parts.size();
  if (n != 3 && n != 4 && n != 6 && n != 7)
  {
    throw RuntimeError("invalid PoseStamped, expected 'x;y;yaw', 'frame_id;x;y;yaw', "
                       "'x;y;z;roll;pitch;yaw' or 'frame_id;x;y;z;roll;pitch;yaw'");
  }
  geometry_msgs::msg::PoseStamped pose;
  size_t i = 0;
  pose.header.frame_id = (n == 4 || n == 7) ? std::string(parts[i++]) : "map";
  pose.pose.position.x = convertFromString<double>(parts[i++]);
  pose.pose.position.y = convertFromString<double>(parts[i++]);
  double roll = 0.0, pitch = 0.0;
  if (n >= 6)
  {
    pose.pose.position.z = convertFromString<double>(parts[i++]);
    roll = convertFromString<double>(parts[i++]);
    pitch = convertFromString<double>(parts[i++]);
  }
  tf2::Quaternion q;
  q.setRPY(roll, pitch, convertFromString<double>(parts[i]));
  pose.pose.orientation.x = q.x();
  pose.pose.orientation.y = q.y();
  pose.pose.orientation.z = q.z();
  pose.pose.orientation.w = q.w();
  return pose;
}
}  // namespace BT
