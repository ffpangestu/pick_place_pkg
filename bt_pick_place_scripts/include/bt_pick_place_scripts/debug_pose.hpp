#include "behaviortree_ros2/bt_action_node.hpp"
#include "geometry_msgs/msg/pose.hpp"

using namespace BT;

class DebugPose : public BT::SyncActionNode
{
public:
    DebugPose(const std::string& name, const BT::NodeConfig& config);

    BT::NodeStatus tick() override;

    static BT::PortsList providedPorts();
};
