cmake_minimum_required(VERSION 3.16)
project(bt_composer)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


find_package(ament_cmake REQUIRED)

find_package(behaviortree_ros2 REQUIRED)
find_package(btcpp_ros2_interfaces REQUIRED)

find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(play_motion2_msgs REQUIRED)
find_package(aruco_pose REQUIRED)


include_directories(include)

set(THIS_PACKAGE_DEPS
    behaviortree_ros2::behaviortree_ros2
    ${play_motion2_msgs_TARGETS}
    ${nav2_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${control_msgs_TARGETS}
    ${trajectory_msgs_TARGETS}
    ${moveit_ros_planning_interface_TARGETS}
    ${std_srvs_TARGETS}
    ${tf2_TARGETS}
    ${tf2_eigen_TARGETS}
    ${aruco_pose_TARGETS}
    ${btcpp_ros2_interfaces_TARGETS} )

######################################################
# Simple example showing how to use and customize the BtExecutionServer
add_executable(bt_composer_node src/bt_composer.cpp)
target_link_libraries(bt_composer_node ${THIS_PACKAGE_DEPS})

##############   NEW   #############################
# Build an Action Client that calls the navigate to pose action (STATIC version)

add_executable(navigate_client
  src/navigate_to_pose.cpp
  src/move_arm_joint_space.cpp
  src/move_arm_cartesian.cpp
  src/spin.cpp
  src/play_motion.cpp
  src/calibrate_from_motion.cpp
  src/grip.cpp
  src/move_head.cpp
  src/move_torso.cpp
  src/debug_pose.cpp
  src/detect_aruco.cpp
  src/navigate_client.cpp)
target_link_libraries(navigate_client ${THIS_PACKAGE_DEPS})

######################################################
# Build BT plugins (shared libs, loaded at runtime)
# Each plugin wraps one BT node source file with BT_REGISTER_NODES

set(plugin_libs
  play_motion_plugin
  navigate_to_pose_plugin
  move_arm_joint_space_plugin
  move_arm_cartesian_plugin
  spin_plugin
  calibrate_from_motion_plugin
  grip_plugin
  move_head_plugin
  debug_pose_plugin
  detect_aruco_plugin
  select_transform_pose_plugin
)

add_library(play_motion_plugin            SHARED src/play_motion.cpp)
add_library(navigate_to_pose_plugin       SHARED src/navigate_to_pose.cpp)
add_library(move_arm_joint_space_plugin   SHARED src/move_arm_joint_space.cpp)
add_library(move_arm_cartesian_plugin     SHARED src/move_arm_cartesian.cpp)
add_library(spin_plugin                   SHARED src/spin.cpp)
add_library(calibrate_from_motion_plugin  SHARED src/calibrate_from_motion.cpp)
add_library(grip_plugin                   SHARED src/grip.cpp)
add_library(move_head_plugin              SHARED src/move_head.cpp)
add_library(debug_pose_plugin             SHARED src/debug_pose.cpp)
add_library(detect_aruco_plugin           SHARED src/detect_aruco.cpp)
add_library(select_transform_pose_plugin  SHARED src/select_transform_pose.cpp)

foreach(bt_plugin ${plugin_libs})
  target_compile_definitions(${bt_plugin} PRIVATE BT_PLUGIN_EXPORT)
  target_link_libraries(${bt_plugin} ${THIS_PACKAGE_DEPS})
endforeach()

######################################################
# Build subscriber_test
add_executable(subscriber_test src/subscriber_test.cpp)
target_link_libraries(subscriber_test ${THIS_PACKAGE_DEPS})

######################################################
# INSTALL

install(TARGETS
  navigate_client
  subscriber_test
  bt_composer_node
  DESTINATION lib/${PROJECT_NAME}
  )

######################################################
# INSTALL plugins for other packages to load

install(TARGETS ${plugin_libs}
  LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
  ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
  RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
  )

######################################################
# INSTALL headers
install(DIRECTORY include/
  DESTINATION include)

######################################################
# INSTALL Behavior.xml's, ROS config and launch files

install(DIRECTORY
    behavior_trees
    config
    launch
    DESTINATION share/${PROJECT_NAME}/
    )

ament_export_include_directories(include)

ament_export_dependencies(behaviortree_ros2 btcpp_ros2_interfaces)

ament_package()