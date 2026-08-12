#include "aruco_pose/select_transform_pose.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<aruco_pose::SelectTransformPose>());
    rclcpp::shutdown();
    return 0;
}