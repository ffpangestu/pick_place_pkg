#include "behaviortree_ros2/bt_action_node.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moveit/move_group_interface/move_group_interface.h"

using namespace BT;

class MoveArmCartesian : public RosActionNode<control_msgs::action::FollowJointTrajectory>
{
public:
  MoveArmCartesian(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<control_msgs::action::FollowJointTrajectory>(name, conf, params)
  {
    moveit_node_ = std::make_shared<rclcpp::Node>(
        "moveit_bt_cartesian",
        rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)})
    );

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(moveit_node_);
    spin_thread_ = std::thread([this]() { executor_->spin(); });

    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(moveit_node_, "arm");
  }

  ~MoveArmCartesian() override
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
    return providedBasicPorts({  BidirectionalPort<geometry_msgs::msg::Pose>("current_eef_pose"),
                                 InputPort<double>("dx"), 
                                 InputPort<double>("dy"),
                                 InputPort<double>("dz")});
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
