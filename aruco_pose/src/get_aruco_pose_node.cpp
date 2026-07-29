#include "aruco_pose/get_aruco_pose.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GetArucoPoseActionServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}