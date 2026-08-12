#include <behaviortree_ros2/bt_service_node.hpp>
#include "aruco_pose/srv/select_transform.hpp"

using namespace BT;

class SelectTransformPose : public RosServiceNode<aruco_pose::srv::SelectTransform>
{
public:
  explicit SelectTransformPose(const std::string& name, const NodeConfig& conf,
                          const RosNodeParams& params)
    : RosServiceNode<aruco_pose::srv::SelectTransform>(name, conf, params)
  {}

  static PortsList providedPorts()
  {
    return providedBasicPorts({
      InputPort<std::vector<int32_t>>("ids"),
      InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("poses"),
      InputPort<int32_t>("target_id"),
      InputPort<std::string>("target_frame_id"),
      InputPort<float>("offset_x"),
      InputPort<float>("offset_y"),
      InputPort<float>("offset_z"),
      OutputPort<geometry_msgs::msg::PoseStamped>("pose")
    });
  }

  bool setRequest(Request::SharedPtr& request) override;

  NodeStatus onResponseReceived(const Response::SharedPtr& response) override;

  virtual NodeStatus onFailure(ServiceNodeErrorCode error) override;

private:
  std::string service_suffix_;
};