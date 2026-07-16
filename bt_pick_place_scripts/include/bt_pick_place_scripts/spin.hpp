#include "behaviortree_ros2/bt_action_node.hpp"
#include "nav2_msgs/action/spin.hpp"

using namespace BT;

class Spin : public RosActionNode<nav2_msgs::action::Spin>
{
public:
  Spin(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<nav2_msgs::action::Spin>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({ InputPort<double>("target_yaw"), InputPort<double>("duration") });
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};
