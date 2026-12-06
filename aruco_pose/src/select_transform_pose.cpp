#include "aruco_pose/select_transform_pose.hpp"

#include <cmath>
#include <limits>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace aruco_pose
{

SelectTransformPose::SelectTransformPose() : Node("select_transform_pose")
{
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    service_ = this->create_service<aruco_pose::srv::SelectTransform>(
        "select_transform_pose",
        std::bind(&SelectTransformPose::handleRequest, this,
                  std::placeholders::_1, std::placeholders::_2));
}

void SelectTransformPose::handleRequest(
    const std::shared_ptr<aruco_pose::srv::SelectTransform::Request> request,
    std::shared_ptr<aruco_pose::srv::SelectTransform::Response> response)
{
    // 0. Basic sanity check on input arrays
    if (request->ids.size() != request->poses.size()) {
        response->success = false;
        response->message = "ids and poses arrays must be the same length";
        return;
    }

    // 1. Filter by the requested id and select the nearest marker
    //    (distance from the camera, poses are expressed in the camera frame).
    //    Strict '<' keeps the first entry when two distances are equal.
    bool found = false;
    size_t idx = 0;
    double min_distance = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < request->ids.size(); ++i) {
        if (request->ids[i] != request->target_id) {
            continue;
        }
        const auto & p = request->poses[i].pose.position;
        const double distance = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        if (distance < min_distance) {
            min_distance = distance;
            idx = i;
            found = true;
        }
    }
    if (!found) {
        response->success = false;
        response->message = "ID " + std::to_string(request->target_id) + " not found";
        return;
    }
    geometry_msgs::msg::PoseStamped source_pose = request->poses[idx];

    // 2. Apply the offset in the marker frame (x, y in the marker plane, z along its
    //    normal), i.e. rotate it with the marker orientation before adding it.
    //    The offset is applied first so that it moves with the marker, then the
    //    shifted pose is transformed into the target frame.
    tf2::Quaternion q_source;
    tf2::fromMsg(source_pose.pose.orientation, q_source);
    q_source.normalize();
    const tf2::Vector3 offset_marker(
        request->offset.position.x, request->offset.position.y, request->offset.position.z);
    const tf2::Vector3 offset_source = tf2::quatRotate(q_source, offset_marker);
    source_pose.pose.position.x += offset_source.x();
    source_pose.pose.position.y += offset_source.y();
    source_pose.pose.position.z += offset_source.z();

    // 3. Transform from the camera frame into the target frame
    geometry_msgs::msg::PoseStamped transformed_pose;
    try {
        transformed_pose = tf_buffer_->transform(
            source_pose, request->target_frame_id, tf2::durationFromSec(0.5));
    } catch (const tf2::TransformException & ex) {
        response->success = false;
        response->message = std::string("Transform failed: ") + ex.what();
        return;
    }

    // 4. Orientation. The rotation part of the offset (a quaternion, all zeros = none) is a
    //    rotation relative to the resulting frame, i.e. it is multiplied from the right.
    //    orientation_mode:
    //      "grasp"  (default, also for ""): top grasp for TIAGo, pose of arm_tool_link (the
    //               end effector of the MoveIt group "arm"). TIAGo's gripper points along
    //               the x axis of arm_tool_link (gripper_grasping_frame 0.141 m along x),
    //               so x points down. The fingers close along z, which lies horizontal,
    //               along the marker's x axis (yaw -90deg, roll = PI, then pitch -90deg).
    //               Then the offset rotation.
    //      "marker": marker orientation in the target frame, then the offset rotation.
    //      "planar": like "marker", but reduced to a yaw (roll = pitch = 0) and z = 0, so the
    //               pose can be sent to Nav2 NavigateToPose. The heading is the horizontal
    //               direction of the z axis of the "marker" result (for a wall marker its
    //               normal, so a 180deg roll/pitch offset makes the robot face the wall).
    std::string mode = request->orientation_mode.empty() ? "grasp" : request->orientation_mode;
    if (mode != "grasp" && mode != "marker" && mode != "planar") {
        response->success = false;
        response->message = "Unknown orientation_mode '" + mode +
                            "', expected grasp, marker or planar";
        return;
    }

    tf2::Quaternion q_offset(0.0, 0.0, 0.0, 1.0);
    {
        tf2::Quaternion q_req;
        tf2::fromMsg(request->offset.orientation, q_req);
        if (q_req.length2() > 1e-12) {
            q_req.normalize();
            q_offset = q_req;
        }
    }

    tf2::Quaternion q_marker;
    tf2::fromMsg(transformed_pose.pose.orientation, q_marker);
    q_marker.normalize();

    tf2::Quaternion q_out;
    if (mode == "grasp") {
        double roll, pitch, yaw;
        tf2::Matrix3x3(q_marker).getRPY(roll, pitch, yaw);
        tf2::Quaternion q_grasp;
        q_grasp.setRPY(M_PI, 0.0, yaw - M_PI_2);  // z down
        tf2::Quaternion q_tool;
        q_tool.setRPY(0.0, -M_PI_2, 0.0);          // x (TIAGo gripper direction) down
        q_out = q_grasp * q_tool * q_offset;
    } else if (mode == "marker") {
        q_out = q_marker * q_offset;
    } else {
        const tf2::Matrix3x3 rot(q_marker * q_offset);
        const double hx = rot.getRow(0).z();
        const double hy = rot.getRow(1).z();
        if (std::hypot(hx, hy) < 1e-3) {
            response->success = false;
            response->message = "planar: the z axis of the pose is vertical, no heading";
            return;
        }
        const double yaw = std::atan2(hy, hx);
        q_out.setRPY(0.0, 0.0, yaw);
        transformed_pose.pose.position.z = 0.0;
    }
    q_out.normalize();
    transformed_pose.pose.orientation = tf2::toMsg(q_out);

    response->success = true;
    response->message = "OK";
    response->pose = transformed_pose;
}

}  // namespace aruco_pose