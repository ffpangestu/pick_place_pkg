cmake_minimum_required(VERSION 3.8)
project(h_da_gazebo_worlds)

find_package(ament_cmake REQUIRED)

# Install the worlds and models into share/h_da_gazebo_worlds
install(DIRECTORY models worlds
  DESTINATION share/${PROJECT_NAME}
)

# Add share/h_da_gazebo_worlds/models to the Gazebo model path when the workspace
# is sourced, so that model://<model_name> URIs in the worlds resolve.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
