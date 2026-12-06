#include "bt_composer/set_speed_limit.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool SetSpeedLimit::setMessage(nav2_msgs::msg::SpeedLimit& msg)
{
  const auto limit = getInput<double>("speed_limit");
  if (!limit)
  {
    RCLCPP_ERROR(node_->get_logger(), "%s: missing input 'speed_limit': %s",
                 name().c_str(), limit.error().c_str());
    return false;
  }
  const bool percentage = getInput<bool>("percentage").value_or(false);

  if (limit.value() < 0.0 || (percentage && limit.value() > 100.0))
  {
    RCLCPP_ERROR(node_->get_logger(), "%s: invalid speed_limit %.3f (%s)", name().c_str(),
                 limit.value(), percentage ? "percent, 0..100" : "m/s, >= 0");
    return false;
  }

  msg.header.stamp = node_->now();
  msg.percentage = percentage;
  msg.speed_limit = limit.value();
  return true;
}

// Plugin registration: registers the class SetSpeedLimit as "SetSpeedLimit".
CreateRosNodePlugin(SetSpeedLimit, "SetSpeedLimit");
