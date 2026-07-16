#include "bt_pick_place_scripts/debug_pose.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

#include <iostream>

DebugPose::DebugPose(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config)
{}

BT::NodeStatus DebugPose::tick()
{
    geometry_msgs::msg::Pose msg;
    if (getInput("eef_pose", msg))
    {
        std::cout << "x: " << msg.position.x << std::endl;
        std::cout << "y: " << msg.position.y << std::endl;
        std::cout << "z: " << msg.position.z << std::endl;
        std::cout << "xr: " << msg.orientation.x << std::endl;
        std::cout << "yr: " << msg.orientation.y << std::endl;
        std::cout << "zr: " << msg.orientation.z << std::endl;
        std::cout << "w: " << msg.orientation.w << std::endl;
        return BT::NodeStatus::SUCCESS;
    }
    else
    {
        std::cout << "DebugPose FAILED " << std::endl;
        return BT::NodeStatus::FAILURE;
    }
}

BT::PortsList DebugPose::providedPorts()
{
    return { BT::InputPort<geometry_msgs::msg::Pose>("eef_pose") };
}