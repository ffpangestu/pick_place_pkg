cmake_minimum_required(VERSION 3.8)
project(bt_composer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---------------- Dependencies ----------------
find_package(ament_cmake REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(btcpp_ros2_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(play_motion2_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(aruco_pose REQUIRED)

set(THIS_PACKAGE_DEPS
  behaviortree_ros2::behaviortree_ros2
  ${btcpp_ros2_interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${control_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  ${play_motion2_msgs_TARGETS}
  ${moveit_ros_planning_interface_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${aruco_pose_TARGETS}
)

# ---------------- Tree execution server (report Section 3.7) ----------------
add_executable(bt_composer_node src/bt_composer.cpp)
target_link_libraries(bt_composer_node ${THIS_PACKAGE_DEPS})

# ---------------- BT Nodes ----------------
# One shared library per BT Node: src/<name>.cpp -> lib<name>_plugin.so.
# The server loads every plugin in share/bt_composer/bt_plugins (config/bt_composer.yaml).
set(BT_PLUGINS
  # Arm manipulation (Section 3.3) and end effector (Section 3.4)
  move_arm_point_to_point
  move_arm_cartesian
  play_motion
  grip
  # Object recognition (Section 3.5)
  detect_aruco
  select_transform_pose
  move_head
  spin
  center_camera
  is_camera_centered_on_aruco
  # Navigation (Section 3.6)
  navigate_to_pose
  set_speed_limit
  is_pose_within_tolerance
  step_toward_pose
  # Tree composition (Section 3.7)
  execute_tree
)

set(BT_PLUGIN_TARGETS)
foreach(plugin ${BT_PLUGINS})
  add_library(${plugin}_plugin SHARED src/${plugin}.cpp)
  target_include_directories(${plugin}_plugin PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_compile_definitions(${plugin}_plugin PRIVATE BT_PLUGIN_EXPORT)
  target_link_libraries(${plugin}_plugin ${THIS_PACKAGE_DEPS})
  list(APPEND BT_PLUGIN_TARGETS ${plugin}_plugin)
endforeach()

# ---------------- Install ----------------
install(TARGETS bt_composer_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ${BT_PLUGIN_TARGETS}
  LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
  ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
  RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
)

# Measurement scripts of the simulation tests (report Sections 4.3 and 4.4)
install(PROGRAMS
  scripts/center_camera_test_run.py
  scripts/center_camera_test_summary.py
  scripts/navigation_test_run.py
  scripts/navigation_test_summary.py
  scripts/approach_test_run.py
  scripts/approach_test_summary.py
  scripts/approach_test_batch.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(behaviortree_ros2 btcpp_ros2_interfaces)

ament_package()
