#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "bt_composer/pose_conversion.hpp"


using namespace BT;

// MoveArmPointToPoint: plan a point-to-point arm motion with MoveIt (plan()) and execute it.
// Report Section 3.3.1. FAILURE if planning fails; planning blocks the tick.
class MoveArmPointToPoint : public RosActionNode<control_msgs::action::FollowJointTrajectory>
{
public:
  MoveArmPointToPoint(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<control_msgs::action::FollowJointTrajectory>(name, conf, params)
  {
    moveit_node_ = std::make_shared<rclcpp::Node>(
        "moveit_bt_point_to_point",
        rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)})
    );

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(moveit_node_);
    spin_thread_ = std::thread([this]() { executor_->spin(); });

    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(moveit_node_, "arm");
  }

  ~MoveArmPointToPoint() override
  {
    if (executor_) {
      executor_->cancel();
    }
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
  }

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({  BidirectionalPort<geometry_msgs::msg::Pose>("current_eef_pose",
                                   "End-effector pose, set to the goal after planning"),
                                 InputPort<geometry_msgs::msg::PoseStamped>("target_pose",
                                   "Optional goal pose (e.g. output of SelectTransformPose). "
                                   "If set, x/y/z/roll/pitch/yaw are ignored."),
                                 InputPort<double>("x", "Goal position in the planning frame (m)"),
                                 InputPort<double>("y", "Goal position in the planning frame (m)"),
                                 InputPort<double>("z", "Goal position in the planning frame (m)"),
                                 InputPort<double>("roll", "Goal orientation (rad)"),
                                 InputPort<double>("pitch", "Goal orientation (rad)"),
                                 InputPort<double>("yaw", "Goal orientation (rad)")});
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;

private:
  rclcpp::Node::SharedPtr moveit_node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
};
