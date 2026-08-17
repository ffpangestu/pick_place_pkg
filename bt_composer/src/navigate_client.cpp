#include <filesystem>
#include <chrono>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "behaviortree_ros2/bt_action_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors.hpp"

#include "behaviortree_ros2/plugins.hpp"
#include "behaviortree_cpp/loggers/groot2_publisher.h"

#include "bt_composer/navigate_to_pose.hpp"
#include "bt_composer/spin.hpp"
#include "bt_composer/grip.hpp"
#include "bt_composer/move_head.hpp"
#include "bt_composer/play_motion.hpp"
#include "bt_composer/calibrate_from_motion.hpp"
#include "bt_composer/move_arm_joint_space.hpp"
#include "bt_composer/move_arm_cartesian.hpp"
#include "bt_composer/debug_pose.hpp"
#include "bt_composer/move_torso.hpp"
#include "bt_composer/detect_aruco.hpp"


using namespace BT;


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto nh = std::make_shared<rclcpp::Node>(
    "bt_node",
    rclcpp::NodeOptions()
        .automatically_declare_parameters_from_overrides(true)
        .parameter_overrides({rclcpp::Parameter("use_sim_time", true)})
  );

  BehaviorTreeFactory factory;
  RosNodeParams params;
  params.nh = nh;
  params.server_timeout = std::chrono::milliseconds(50000);
  params.wait_for_server_timeout = std::chrono::milliseconds(20000);
  
  factory.registerNodeType<DebugPose>("DebugPose");

  params.default_port_value = "navigate_to_pose";
  factory.registerNodeType<NavigateToPose>("NavigateToPose", params);

  params.default_port_value = "spin";
  factory.registerNodeType<Spin>("Spin", params);

  params.default_port_value = "head_controller/follow_joint_trajectory";
  factory.registerNodeType<MoveHead>("MoveHead", params);

  params.default_port_value = "torso_controller/follow_joint_trajectory";
  factory.registerNodeType<MoveTorso>("MoveTorso", params);

  params.default_port_value = "arm_controller/follow_joint_trajectory";
  factory.registerNodeType<MoveArmJointSpace>("MoveArmJointSpace", params);

  params.default_port_value = "arm_controller/follow_joint_trajectory";
  factory.registerNodeType<MoveArmCartesian>("MoveArmCartesian", params);

  params.default_port_value = "gripper_controller/follow_joint_trajectory";
  factory.registerNodeType<Grip>("Grip", params);

  params.default_port_value = "play_motion2";
  factory.registerNodeType<PlayMotion>("PlayMotion", params);

  factory.registerNodeType<CalibrateFromMotion>("CalibrateFromMotion", params);

  params.default_port_value = "get_aruco_pose";
  factory.registerNodeType<DetectAruco>("DetectAruco", params);

  auto blackboard = Blackboard::create();

  geometry_msgs::msg::Pose current_eef_pose;
  blackboard->set("current_eef_pose", current_eef_pose);

  std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("bt_composer");
  std::filesystem::path xml_path = std::filesystem::path(pkg_share_dir) / "behavior_trees" / "test_gripper.xml";

  auto tree = factory.createTreeFromFile(xml_path.string(), blackboard);

  // Groot2 logger
  Groot2Publisher publisher(tree); // Uses the default port 1667

  for (int i=0; i<1; i++){
    tree.tickWhileRunning();
  }

  return 0;
}
