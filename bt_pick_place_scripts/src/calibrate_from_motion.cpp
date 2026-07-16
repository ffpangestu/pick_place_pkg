#include "bt_pick_place_scripts/calibrate_from_motion.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "behaviortree_ros2/plugins.hpp"
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include "tf2_eigen/tf2_eigen.hpp"

bool CalibrateFromMotion::setGoal(RosActionNode::Goal& goal)
{
  auto move_name = getInput<std::string>("move_name").value();

  goal.motion_name = move_name;
  goal.skip_planning = false;

  robot_model_loader::RobotModelLoader robot_model_loader(moveit_node_, "robot_description");
  const moveit::core::RobotModelPtr& kinematic_model = robot_model_loader.getModel();
  
  if (!kinematic_model) {
    std::cout << "Failed to load robot model!" << std::endl;
    return false;
  }

  moveit::core::RobotState robot_state(kinematic_model);

  std::vector<std::string> joint_names;
  std::vector<double> joint_positions;
  if (move_name == "home"){
    std::vector<std::string> joint_names = {
      "torso_lift_joint", "arm_1_joint", "arm_2_joint", "arm_3_joint", 
      "arm_4_joint", "arm_5_joint", "arm_6_joint", "arm_7_joint"
    };

    std::vector<double> joint_positions = {
      0.15, 0.50, -1.34, -0.48, 1.94, -1.49, 1.37, 0.0
    };
  } else if (move_name == "prepare_grasp"){
    std::vector<std::string> joint_names = {
      "torso_lift_joint", "arm_1_joint", "arm_2_joint", "arm_3_joint", 
      "arm_4_joint", "arm_5_joint", "arm_6_joint", "arm_7_joint"
    };

    std::vector<double> joint_positions = {
      0.34, 0.10, 0.47, -0.20, 1.56, 1.60, 0.25, 1.19
    };
  }

  for (size_t i = 0; i < joint_names.size(); ++i) {
    robot_state.setJointPositions(joint_names[i], &joint_positions[i]);
  }
  robot_state.update();

  const Eigen::Isometry3d& end_effector_state = robot_state.getGlobalLinkTransform("arm_7_link");
  geometry_msgs::msg::Pose current_eef_pose = tf2::toMsg(end_effector_state);
  setOutput("current_eef_pose", current_eef_pose);

  return true;
}

NodeStatus CalibrateFromMotion::onResultReceived(const RosActionNode::WrappedResult& wr)
{
  RCLCPP_INFO(logger(), "%s: onResultReceived. Done = %s", name().c_str(),
              wr.result ? "true" : "false");

  return wr.result ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus CalibrateFromMotion::onFailure(ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
  return NodeStatus::FAILURE;
}

void CalibrateFromMotion::onHalt()
{
  RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

// Plugin registration.
// The class CalibrateFromMotion will self register with name  "CalibrateFromMotion".
CreateRosNodePlugin(CalibrateFromMotion, "CalibrateFromMotion");
