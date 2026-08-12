cmake_minimum_required(VERSION 3.16)
project(bt_pick_place_scripts)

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
find_package(gripping REQUIRED)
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
    ${gripping_TARGETS}
    ${aruco_pose_TARGETS}
    ${btcpp_ros2_interfaces_TARGETS} )

######################################################
# Simple example showing how to use and customize the BtExecutionServer
add_executable(bt_composer src/bt_composer.cpp)
target_link_libraries(bt_composer ${THIS_PACKAGE_DEPS})

######################################################
# Build an Action Client that calls the sleep action (STATIC version)

add_executable(sleep_client
  src/sleep_action.cpp
  src/sleep_client.cpp)
target_link_libraries(sleep_client ${THIS_PACKAGE_DEPS})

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
  src/debug_pose.cpp
  src/navigate_client.cpp)
target_link_libraries(navigate_client ${THIS_PACKAGE_DEPS})

######################################################
# Build BT plugins (shared libs, loaded at runtime)
# Each plugin wraps one BT node source file with BT_REGISTER_NODES

set(plugin_libs
  sleep_plugin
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

  kilian_control_gripper_plugin
  kilian_get_object_pose_plugin
  kilian_move_arm_plugin
)

add_library(sleep_plugin                  SHARED src/sleep_action.cpp)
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

add_library(kilian_control_gripper_plugin SHARED src/kilian_control_gripper.cpp)
add_library(kilian_get_object_pose_plugin SHARED src/kilian_get_object_pose.cpp)
add_library(kilian_move_arm_plugin        SHARED src/kilian_move_arm.cpp)

foreach(bt_plugin ${plugin_libs})
  target_compile_definitions(${bt_plugin} PRIVATE BT_PLUGIN_EXPORT)
  target_link_libraries(${bt_plugin} ${THIS_PACKAGE_DEPS})
endforeach()

######################################################
# Build a client that calls the sleep action (Plugin version)

add_executable(sleep_client_dyn src/sleep_client.cpp)
target_compile_definitions(sleep_client_dyn PRIVATE USE_SLEEP_PLUGIN )
target_link_libraries(sleep_client_dyn sleep_plugin )
target_link_libraries(sleep_client_dyn ${THIS_PACKAGE_DEPS})

######################################################
# Build Server
add_executable(sleep_server src/sleep_server.cpp)
target_link_libraries(sleep_server ${THIS_PACKAGE_DEPS})

######################################################
# Build subscriber_test
add_executable(subscriber_test src/subscriber_test.cpp)
target_link_libraries(subscriber_test ${THIS_PACKAGE_DEPS})

######################################################
# the SetBool test
add_executable(bool_client src/bool_client.cpp src/set_bool_node.cpp)
target_link_libraries(bool_client ${THIS_PACKAGE_DEPS})

add_executable(bool_server src/bool_server.cpp )
target_link_libraries(bool_server ${THIS_PACKAGE_DEPS})

######################################################
# INSTALL

install(TARGETS
  sleep_client
  sleep_client_dyn
  navigate_client
  sleep_server
  subscriber_test
  bt_composer
  bool_client
  bool_server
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