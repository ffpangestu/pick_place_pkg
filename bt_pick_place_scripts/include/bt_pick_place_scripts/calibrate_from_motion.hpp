#include "behaviortree_ros2/bt_action_node.hpp"
#include "play_motion2_msgs/action/play_motion2.hpp"
#include "moveit/move_group_interface/move_group_interface.h"

using namespace BT;

class CalibrateFromMotion : public RosActionNode<play_motion2_msgs::action::PlayMotion2>
{
public:
  CalibrateFromMotion(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<play_motion2_msgs::action::PlayMotion2>(name, conf, params)
  {
    moveit_node_ = std::make_shared<rclcpp::Node>(
        "moveit_bt_calibrate_from_motion",
        rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)})
    );

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(moveit_node_);
    spin_thread_ = std::thread([this]() { executor_->spin(); });

    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(moveit_node_, "arm");
  }

  ~CalibrateFromMotion() override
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
    return providedBasicPorts({ InputPort<std::string>("move_name"), OutputPort<geometry_msgs::msg::Pose>("current_eef_pose") });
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
