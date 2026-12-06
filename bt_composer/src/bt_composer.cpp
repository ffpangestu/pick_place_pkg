#include <atomic>
#include <sstream>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <behaviortree_ros2/tree_execution_server.hpp>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>

// ROS2 Node that executes a behaviour tree on request via the ROS2 Action
// btcpp_ros2_interfaces/action/ExecuteTree (report Section 3.7).
// Plugins and tree XML files are loaded from the configuration file (bt_composer.yaml).
class BTComposer : public BT::TreeExecutionServer
{
public:
  BTComposer(const rclcpp::NodeOptions& options) : TreeExecutionServer(options)
  {}

  // Only one tree can run per server. A second goal while a tree is running is
  // rejected instead of being queued: the server would otherwise join the running
  // tree's thread, which deadlocks if the running tree itself sent the goal
  // (ExecuteTree BT Node pointing at its own server).
  // "Running" means the tree has ticked recently, so a tree that ended with an
  // exception (which skips onTreeExecutionCompleted) does not block the server.
  bool onGoalReceived(const std::string& tree_name, const std::string& /*payload*/) override
  {
    if (isTreeRunning())
    {
      RCLCPP_WARN(node()->get_logger(),
                  "Rejecting tree '%s': another tree is still running on this server.",
                  tree_name.c_str());
      return false;
    }
    // Count the server as busy from now on, also while the tree is being created
    markTick();
    return true;
  }

  void onTreeCreated(BT::Tree& tree) override
  {
    root_blackboard_ = tree.rootBlackboard();
    // The goal payload ("key=value,key=value") initialises the blackboard of the tree,
    // because trees on different servers do not share a blackboard.
    // Values are stored as strings; ports convert them to their own type on read.
    std::stringstream ss(goalPayload());
    std::string item;
    while (std::getline(ss, item, ','))
    {
      const auto eq = item.find('=');
      if (eq == std::string::npos)
      {
        continue;
      }
      const auto key = BT::StringView(item).substr(0, eq);
      const auto trimmed_key = std::string(key.data(), key.size());
      tree.rootBlackboard()->set<std::string>(trimmed_key, item.substr(eq + 1));
      RCLCPP_INFO(node()->get_logger(), "Blackboard from payload: %s = %s",
                  trimmed_key.c_str(), item.substr(eq + 1).c_str());
    }
    logger_cout_ = std::make_shared<BT::StdCoutLogger>(tree);
    markTick();
  }

  std::optional<BT::NodeStatus> onLoopAfterTick(BT::NodeStatus /*status*/) override
  {
    markTick();
    return std::nullopt;
  }

  std::optional<std::string> onTreeExecutionCompleted(BT::NodeStatus status,
                                                      bool /*was_cancelled*/) override
  {
    logger_cout_.reset();
    last_tick_ns_ = 0;

    // Return value of the tree: if it wrote a PoseStamped to the blackboard entry
    // "result_pose", send it back in the return message as "frame_id;x;y;yaw"
    // (same format the PoseStamped port accepts as a string).
    if (status == BT::NodeStatus::SUCCESS)
    {
      auto bb = root_blackboard_;
      if (bb)
      {
        auto pose = bb->getAnyLocked("result_pose");
        if (pose)
        {
          if (auto stamped = pose.get()->tryCast<geometry_msgs::msg::PoseStamped>())
          {
            const auto& p = stamped->pose;
            double roll, pitch, yaw;
            tf2::Quaternion q(p.orientation.x, p.orientation.y, p.orientation.z,
                              p.orientation.w);
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            return stamped->header.frame_id + ";" + std::to_string(p.position.x) + ";" +
                   std::to_string(p.position.y) + ";" + std::to_string(yaw);
          }
        }
      }
    }
    return std::nullopt;
  }

private:
  static int64_t nowNs()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void markTick() { last_tick_ns_ = nowNs(); }

  bool isTreeRunning() const
  {
    // Trees tick at tick_frequency (100 Hz by default), but a single tick can block
    // for several seconds while an arm BT Node plans (MoveIt default: 5 s).
    // Ten seconds without a tick means no tree is running any more.
    constexpr int64_t kStaleNs = 10'000'000'000;
    const int64_t last = last_tick_ns_;
    return last != 0 && (nowNs() - last) < kStaleNs;
  }

  BT::Blackboard::Ptr root_blackboard_;
  std::shared_ptr<BT::StdCoutLogger> logger_cout_;
  std::atomic<int64_t> last_tick_ns_{0};
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  auto action_server = std::make_shared<BTComposer>(options);

  // Workaround for a bug in MultiThreadedExecutor where it can deadlock when spinning without a timeout.
  // Deadlock is caused when Publishers or Subscribers are dynamically removed as the node is spinning.
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 0, false,
                                                std::chrono::milliseconds(250));
  exec.add_node(action_server->node());
  exec.spin();
  exec.remove_node(action_server->node());

  rclcpp::shutdown();
}
