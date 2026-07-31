#include "behaviortree_ros2/bt_action_node.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "aruco_pose/action/get_aruco_pose.hpp"

using namespace BT;

class DetectAruco : public RosActionNode<aruco_pose::action::GetArucoPose>
{
public:
  DetectAruco(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<aruco_pose::action::GetArucoPose>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
  return providedBasicPorts({
      OutputPort<std::vector<int32_t>>("ids"),
      OutputPort<std::vector<geometry_msgs::msg::PoseStamped>>("poses")
    });
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};