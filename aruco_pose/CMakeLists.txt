cmake_minimum_required(VERSION 3.8)
project(aruco_pose)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---------------- Dependencies ----------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# ---------------- Interface generation ----------------
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/GetArucoPose.action"
  "srv/SelectTransform.srv"
  DEPENDENCIES geometry_msgs
)

# Needed so this same package can both define AND use the action type below.
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

# ---------------- Detect: action server /get_aruco_pose (report Section 3.5.1) ----------------
add_executable(get_aruco_pose
  src/get_aruco_pose.cpp
  src/get_aruco_pose_node.cpp
)

target_include_directories(get_aruco_pose PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(get_aruco_pose
  rclcpp
  rclcpp_action
  geometry_msgs
  sensor_msgs
  tf2
  tf2_geometry_msgs
  cv_bridge
  OpenCV
)

target_link_libraries(get_aruco_pose
  ${cpp_typesupport_target}
  ${OpenCV_LIBRARIES}
)


# ---------------- Select and Transform: service /select_transform_pose (Section 3.5.2) -------
add_executable(select_transform_pose
  src/select_transform_pose.cpp
  src/select_transform_pose_node.cpp
)

target_include_directories(select_transform_pose PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(select_transform_pose
  rclcpp
  tf2
  tf2_ros
  tf2_geometry_msgs
  geometry_msgs
)

target_link_libraries(select_transform_pose
  ${cpp_typesupport_target}
)

# ---------------- Install ----------------
install(TARGETS get_aruco_pose select_transform_pose
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()