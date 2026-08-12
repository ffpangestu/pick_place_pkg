#ifndef ARUCO_POSE__SELECT_TRANSFORM_POSE_HPP_
#define ARUCO_POSE__SELECT_TRANSFORM_POSE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <aruco_pose/srv/select_transform.hpp>

namespace aruco_pose
{

class SelectTransformPose : public rclcpp::Node
{
public:
    SelectTransformPose();

private:
    void handleRequest(
        const std::shared_ptr<aruco_pose::srv::SelectTransform::Request> request,
        std::shared_ptr<aruco_pose::srv::SelectTransform::Response> response);

    rclcpp::Service<aruco_pose::srv::SelectTransform>::SharedPtr service_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace aruco_pose

#endif  // ARUCO_POSE__SELECT_TRANSFORM_POSE_HPP_