#include <filesystem>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "behaviortree_ros2/bt_action_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors.hpp"

#include "behaviortree_ros2/plugins.hpp"
#include "behaviortree_cpp/loggers/groot2_publisher.h"

#include "bt_pick_place_scripts/navigate_to_pose.hpp"
#include "bt_pick_place_scripts/spin.hpp"
#include "bt_pick_place_scripts/grip.hpp"
#include "bt_pick_place_scripts/move_head.hpp"
#include "bt_pick_place_scripts/play_motion.hpp"
#include "bt_pick_place_scripts/calibrate_from_motion.hpp"
#include "bt_pick_place_scripts/move_arm_joint_space.hpp"
#include "bt_pick_place_scripts/move_arm_cartesian.hpp"
#include "bt_pick_place_scripts/debug_pose.hpp"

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
  
  factory.registerNodeType<DebugPose>("DebugPose");

  params.default_port_value = "navigate_to_pose";
  factory.registerNodeType<NavigateToPose>("NavigateToPose", params);

  params.default_port_value = "spin";
  factory.registerNodeType<Spin>("Spin", params);

  params.default_port_value = "head_controller/follow_joint_trajectory";
  factory.registerNodeType<MoveHead>("MoveHead", params);

  params.default_port_value = "arm_controller/follow_joint_trajectory";
  factory.registerNodeType<MoveArmJointSpace>("MoveArmJointSpace", params);

  params.default_port_value = "arm_controller/follow_joint_trajectory";
  factory.registerNodeType<MoveArmCartesian>("MoveArmCartesian", params);

  params.default_port_value = "gripper_controller/follow_joint_trajectory";
  factory.registerNodeType<Grip>("Grip", params);

  params.default_port_value = "play_motion2";
  factory.registerNodeType<PlayMotion>("PlayMotion", params);

  factory.registerNodeType<CalibrateFromMotion>("CalibrateFromMotion", params);

  auto blackboard = Blackboard::create();

  geometry_msgs::msg::Pose current_eef_pose;
  blackboard->set("current_eef_pose", current_eef_pose);

  std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("bt_pick_place_scripts");
  std::filesystem::path xml_path = std::filesystem::path(pkg_share_dir) / "behavior_trees" / "test_gripper.xml";

  auto tree = factory.createTreeFromFile(xml_path.string(), blackboard);

  // Groot2 logger
  Groot2Publisher publisher(tree); // Uses the default port 1667

  for (int i=0; i<1; i++){
    tree.tickWhileRunning();
  }

  return 0;
}
