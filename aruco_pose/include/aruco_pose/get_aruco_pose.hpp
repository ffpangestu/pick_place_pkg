#ifndef ARUCO_POSE__GET_ARUCO_POSE_HPP_
#define ARUCO_POSE__GET_ARUCO_POSE_HPP_

#include <memory>
#include <string>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>

#include "aruco_pose/action/get_aruco_pose.hpp"

class GetArucoPoseActionServer : public rclcpp::Node
{
public:
  using GetArucoPose = aruco_pose::action::GetArucoPose;
  using GoalHandlePose = rclcpp_action::ServerGoalHandle<GetArucoPose>;

  GetArucoPoseActionServer();

private:
  // ---------------- Sensor callbacks ----------------
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
  static std::string strip_leading_slash(const std::string & frame_id);

  // ---------------- ArUco pose computation ----------------
  bool compute_poses_from_latest_image(
    std::vector<int32_t> & ids_out,
    std::vector<geometry_msgs::msg::PoseStamped> & poses_out,
    std::string & error_msg);

  // ---------------- Action server logic ----------------
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const GetArucoPose::Goal> goal);

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandlePose> goal_handle);

  void handle_accepted(const std::shared_ptr<GoalHandlePose> goal_handle);

  void execute_action(const std::shared_ptr<GoalHandlePose> goal_handle);

  // ---------------- Members ----------------
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp_action::Server<GetArucoPose>::SharedPtr action_server_;

  cv::Ptr<cv::aruco::Dictionary> aruco_dict_;
  cv::Ptr<cv::aruco::DetectorParameters> aruco_params_;
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;

  std::mutex mutex_;
  sensor_msgs::msg::Image::SharedPtr last_image_msg_;
  bool have_camera_info_{false};
  std::string camera_frame_;

  double marker_size_;
  int marker_id_;
  std::string image_topic_;
  std::string camera_info_topic_;
  std::string target_frame_;
};

#endif  // ARUCO_POSE__GET_ARUCO_POSE_HPP_