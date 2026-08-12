#include "aruco_pose/select_transform_pose.hpp"

#include <algorithm>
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

    // 1. Find the requested id
    auto it = std::find(request->ids.begin(), request->ids.end(), request->target_id);
    if (it == request->ids.end()) {
        response->success = false;
        response->message = "ID " + std::to_string(request->target_id) + " not found";
        return;
    }
    size_t idx = std::distance(request->ids.begin(), it);
    const auto & source_pose = request->poses[idx];

    // 2. Transform to base_link
    geometry_msgs::msg::PoseStamped transformed_pose;
    try {
        transformed_pose = tf_buffer_->transform(
            source_pose, request->target_frame_id, tf2::durationFromSec(0.5));
    } catch (const tf2::TransformException & ex) {
        response->success = false;
        response->message = std::string("Transform failed: ") + ex.what();
        return;
    }

    // 3. Apply offsets
    transformed_pose.pose.position.x += request->offset.position.x;
    transformed_pose.pose.position.y += request->offset.position.y;
    transformed_pose.pose.position.z += request->offset.position.z;

    response->success = true;
    response->message = "OK";
    response->pose = transformed_pose;
}

}  // namespace aruco_pose