#include "behaviortree_ros2/bt_action_node.hpp"
#include "geometry_msgs/msg/pose.hpp"

using namespace BT;

class DebugPose : public SyncActionNode
{
public:
    DebugPose(const std::string& name, const NodeConfig& config);

    NodeStatus tick() override;

    static PortsList providedPorts();
};
