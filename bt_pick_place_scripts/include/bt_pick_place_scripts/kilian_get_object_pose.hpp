
#include "behaviortree_ros2/bt_action_node.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "gripping/action/get_object_pose.hpp"

using namespace BT;

class KilianGetObjectPose : public RosActionNode<gripping::action::GetObjectPose>
{
public:
  KilianGetObjectPose(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosActionNode<gripping::action::GetObjectPose>(name, conf, params)
  {
  }

  static BT::PortsList providedPorts()
  {
   return providedBasicPorts({ 
                                OutputPort<bool>("success"),
                                OutputPort<geometry_msgs::msg::PoseStamped>("object_pose"),
                                OutputPort<std::string>("message")});
                               
  }

  bool setGoal(Goal& goal) override;

  void onHalt() override;

  BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

  virtual BT::NodeStatus onFailure(ActionNodeErrorCode error) override;


};
