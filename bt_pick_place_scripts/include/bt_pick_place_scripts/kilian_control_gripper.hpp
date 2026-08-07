#include "behaviortree_ros2/bt_action_node.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "gripping/action/control_gripper.hpp"

using namespace BT;

class KilianControlGripper : public RosActionNode<gripping::action::ControlGripper>
{
public:
 KilianControlGripper(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<gripping::action::ControlGripper>(name, conf, params)
  {  }


  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({ 
                                 InputPort<float_t>("target_percent"), 
                                 OutputPort<bool>("success"),
                                OutputPort<float_t>("final_position"),
                                OutputPort<bool>("object_grasped")});
                               
  }
  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;

};
