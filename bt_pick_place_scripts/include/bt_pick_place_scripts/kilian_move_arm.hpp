#include "behaviortree_ros2/bt_action_node.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "gripping/action/move_arm.hpp"

using namespace BT;

class KilianMoveArm
 : public RosActionNode<gripping::action::MoveArm>
{
public:
  KilianMoveArm
  (const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<gripping::action::MoveArm>(name, conf, params)
  {}

  static PortsList providedPorts()
  {
    return providedBasicPorts({  // INputPorts
        InputPort<double>("x"),
        InputPort<double>("y"),
        InputPort<double>("z"),
        InputPort<double>("rx"),
        InputPort<double>("ry"),
        InputPort<double>("rz"),
        InputPort<bool>("cartesian"),
        //OutputPorts
        OutputPort<bool>("ret_val"),
        OutputPort<float>("planning_time"),
        OutputPort<float>("traj_length"),
        OutputPort<int>("waypoints"),
        OutputPort<float>("exec_duration"),
        OutputPort<bool> ("ret_val")});
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;
};
