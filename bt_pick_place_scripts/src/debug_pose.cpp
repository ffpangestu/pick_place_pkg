#include "bt_pick_place_scripts/debug_pose.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "behaviortree_cpp/bt_factory.h"

#include <iostream>

DebugPose::DebugPose(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config)
{}

BT::NodeStatus DebugPose::tick()
{
    geometry_msgs::msg::PoseStamped msg;
    if (getInput("pose", msg))
    {
        std::cout << "frame_id: " << msg.header.frame_id << std::endl;

        std::cout << "x: " << msg.pose.position.x << std::endl;
        std::cout << "y: " << msg.pose.position.y << std::endl;
        std::cout << "z: " << msg.pose.position.z << std::endl;
        std::cout << "xr: " << msg.pose.orientation.x << std::endl;
        std::cout << "yr: " << msg.pose.orientation.y << std::endl;
        std::cout << "zr: " << msg.pose.orientation.z << std::endl;
        std::cout << "w: " << msg.pose.orientation.w << std::endl;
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
    return { InputPort<geometry_msgs::msg::PoseStamped>("pose") };
}

BT_REGISTER_NODES(factory)
{
    factory.registerNodeType<DebugPose>("DebugPose");
}