#include "aruco_pose/get_aruco_pose.hpp"

#include <cmath>
#include <algorithm>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "cv_bridge/cv_bridge.h"

using std::placeholders::_1;
using std::placeholders::_2;

GetArucoPoseActionServer::GetArucoPoseActionServer()
: Node("aruco_pose_node"),
  tf_buffer_(this->get_clock()),
  tf_listener_(tf_buffer_)
{
  this->declare_parameter<double>("marker_size", 0.05);
  this->declare_parameter<int>("marker_id", 584);
  this->declare_parameter<std::string>("image_topic", "/head_front_camera/rgb/image_raw");
  this->declare_parameter<std::string>("camera_info_topic", "/head_front_camera/rgb/camera_info");
  this->declare_parameter<std::string>("target_frame", "base_footprint");

  marker_size_ = this->get_parameter("marker_size").as_double();
  marker_id_ = this->get_parameter("marker_id").as_int();
  image_topic_ = this->get_parameter("image_topic").as_string();
  camera_info_topic_ = this->get_parameter("camera_info_topic").as_string();
  target_frame_ = this->get_parameter("target_frame").as_string();

  aruco_dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_ARUCO_ORIGINAL);
  aruco_params_ = cv::aruco::DetectorParameters::create();

  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    image_topic_, qos,
    std::bind(&GetArucoPoseActionServer::imageCallback, this, _1));

  camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic_, qos,
    std::bind(&GetArucoPoseActionServer::cameraInfoCallback, this, _1));

  action_server_ = rclcpp_action::create_server<GetArucoPose>(
    this, "/get_aruco_pose",
    std::bind(&GetArucoPoseActionServer::handle_goal, this, _1, _2),
    std::bind(&GetArucoPoseActionServer::handle_cancel, this, _1),
    std::bind(&GetArucoPoseActionServer::handle_accepted, this, _1));

  RCLCPP_INFO(this->get_logger(), "Aruco detection action server is now ready!");
}

// ---------------- Sensor callbacks ----------------

void GetArucoPoseActionServer::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (have_camera_info_) return;

  camera_matrix_ = (cv::Mat_<double>(3, 3) <<
    msg->k[0], msg->k[1], msg->k[2],
    msg->k[3], msg->k[4], msg->k[5],
    msg->k[6], msg->k[7], msg->k[8]);

  dist_coeffs_ = cv::Mat(static_cast<int>(msg->d.size()), 1, CV_64F);
  for (size_t i = 0; i < msg->d.size(); i++) {
    dist_coeffs_.at<double>(static_cast<int>(i), 0) = msg->d[i];
  }

  camera_frame_ = strip_leading_slash(msg->header.frame_id);
  have_camera_info_ = true;
}

void GetArucoPoseActionServer::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  last_image_msg_ = msg;
}

std::string GetArucoPoseActionServer::strip_leading_slash(const std::string & frame_id)
{
  if (!frame_id.empty() && frame_id[0] == '/') return frame_id.substr(1);
  return frame_id;
}

// ---------------- Aruco pose computation ----------------
bool GetArucoPoseActionServer::compute_poses_from_latest_image(
  std::vector<int32_t> & ids_out,
  std::vector<geometry_msgs::msg::PoseStamped> & poses_out,
  std::string & error_msg)
{
  sensor_msgs::msg::Image::SharedPtr current_image;
  cv::Mat current_camera_matrix, current_dist_coeffs;
  std::string current_camera_frame;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_camera_info_ || !last_image_msg_) {
      error_msg = "Waiting for camera info and image.";
      return false;
    }
    current_image = last_image_msg_;
    current_camera_matrix = camera_matrix_.clone();
    current_dist_coeffs = dist_coeffs_.clone();
    current_camera_frame = camera_frame_;
  }

  cv_bridge::CvImagePtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvCopy(current_image, "bgr8");
  } catch (const cv_bridge::Exception & e) {
    error_msg = std::string("cv_bridge exception: ") + e.what();
    return false;
  }

  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  cv::aruco::detectMarkers(cv_ptr->image, aruco_dict_, corners, ids, aruco_params_);

  if (ids.empty()) {
    error_msg = "No Aruco found.";
    return false;
  }

  std::vector<cv::Vec3d> rvecs, tvecs;
  cv::aruco::estimatePoseSingleMarkers(
    corners, static_cast<float>(marker_size_),
    current_camera_matrix, current_dist_coeffs, rvecs, tvecs);

  ids_out.clear();
  poses_out.clear();

  for (size_t idx = 0; idx < ids.size(); idx++) {
    geometry_msgs::msg::PoseStamped marker_pose;
    marker_pose.header.stamp = current_image->header.stamp;
    marker_pose.header.frame_id = current_camera_frame;
    marker_pose.pose.position.x = tvecs[idx][0];
    marker_pose.pose.position.y = tvecs[idx][1];
    marker_pose.pose.position.z = tvecs[idx][2];

    cv::Mat rot_mat;
    cv::Rodrigues(rvecs[idx], rot_mat);
    double trace = rot_mat.at<double>(0, 0) + rot_mat.at<double>(1, 1) + rot_mat.at<double>(2, 2);
    double qw = std::sqrt(std::max(0.0, 1.0 + trace)) / 2.0;
    double qx = std::sqrt(std::max(0.0, 1.0 + rot_mat.at<double>(0, 0) - rot_mat.at<double>(1, 1) - rot_mat.at<double>(2, 2))) / 2.0;
    double qy = std::sqrt(std::max(0.0, 1.0 - rot_mat.at<double>(0, 0) + rot_mat.at<double>(1, 1) - rot_mat.at<double>(2, 2))) / 2.0;
    double qz = std::sqrt(std::max(0.0, 1.0 - rot_mat.at<double>(0, 0) - rot_mat.at<double>(1, 1) + rot_mat.at<double>(2, 2))) / 2.0;

    qx = std::copysign(qx, rot_mat.at<double>(2, 1) - rot_mat.at<double>(1, 2));
    qy = std::copysign(qy, rot_mat.at<double>(0, 2) - rot_mat.at<double>(2, 0));
    qz = std::copysign(qz, rot_mat.at<double>(1, 0) - rot_mat.at<double>(0, 1));

    tf2::Quaternion q_marker(qx, qy, qz, qw);
    q_marker.normalize();
    marker_pose.pose.orientation = tf2::toMsg(q_marker);

    // Transform into target frame
    geometry_msgs::msg::PoseStamped measured_pose_in_target;
    try {
      measured_pose_in_target = tf_buffer_.transform(
        marker_pose, target_frame_, tf2::durationFromSec(1.0));
    } catch (const tf2::TransformException & ex) {
      // Skip this marker on transform failure, continue with the rest
      RCLCPP_WARN(this->get_logger(), "TF transform failed for marker %d: %s", ids[idx], ex.what());
      continue;
    }

    // Orient gripper: TCP facing down (roll=PI), yaw offset -90deg from marker
    tf2::Quaternion q_measured;
    tf2::fromMsg(measured_pose_in_target.pose.orientation, q_measured);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q_measured).getRPY(roll, pitch, yaw);
    double grasp_yaw = yaw - M_PI_2;

    tf2::Quaternion q_grasp;
    q_grasp.setRPY(M_PI, 0.0, grasp_yaw);
    q_grasp.normalize();

    geometry_msgs::msg::PoseStamped grasp_pose = measured_pose_in_target;
    grasp_pose.header.frame_id = target_frame_;
    grasp_pose.header.stamp = this->now();
    grasp_pose.pose.orientation = tf2::toMsg(q_grasp);

    ids_out.push_back(ids[idx]);
    poses_out.push_back(grasp_pose);
  }

  if (ids_out.empty()) {
    error_msg = "All Marker Transforms failed.";
    return false;
  }

  return true;
}

// ---------------- Action server logic ----------------

rclcpp_action::GoalResponse GetArucoPoseActionServer::handle_goal(
  const rclcpp_action::GoalUUID & /*uuid*/,
  std::shared_ptr<const GetArucoPose::Goal> /*goal*/)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse GetArucoPoseActionServer::handle_cancel(
  const std::shared_ptr<GoalHandlePose> /*goal_handle*/)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

void GetArucoPoseActionServer::handle_accepted(const std::shared_ptr<GoalHandlePose> goal_handle)
{
  // Execute directly - a single detection pass is fast, no need for a worker thread.
  execute_action(goal_handle);
}

void GetArucoPoseActionServer::execute_action(const std::shared_ptr<GoalHandlePose> goal_handle)
{
  auto result = std::make_shared<GetArucoPose::Result>();

  std::vector<int32_t> ids;
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  std::string error_msg;

  if (compute_poses_from_latest_image(ids, poses, error_msg)) {
    result->ids = ids;
    result->poses = poses;
    result->success = true;
    result->message = "Pose detection completed.";
    goal_handle->succeed(result);
  } else {
    result->success = false;
    result->message = error_msg;
    goal_handle->abort(result);
  }
}