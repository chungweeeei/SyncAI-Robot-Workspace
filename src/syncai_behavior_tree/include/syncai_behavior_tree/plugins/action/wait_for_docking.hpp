#ifndef SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__WAIT_FOR_DOCKING_HPP_
#define SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__WAIT_FOR_DOCKING_HPP_

#include <chrono>
#include <optional>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "syncai_behavior_tree/docking_check.hpp"

namespace syncai_behavior_tree
{

/**
 * @brief RUNNING until a robot that docks itself reports charging on
 * `charge_status` (std_msgs/UInt8, syncai_driver_manager, latched), then
 * SUCCESS; FAILURE when it reports a failed docking, or after `timeout` ms.
 * The rules are DockingCheck's (docking_check.hpp).
 *
 * The subscription is made with the tree and kept, so the latched value is
 * there at onStart(); own callback group and executor, spun without
 * blocking on every tick, as WaitForCharging. A failure writes the
 * report_failure() keys with the values seen, for the navigator's
 * DOCK_FAILED.
 */
class WaitForDocking : public BT::StatefulActionNode
{
public:
  WaitForDocking(const std::string & name, const BT::NodeConfiguration & conf);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<int>("timeout", 90000, "Milliseconds before giving up with FAILURE"),
      BT::InputPort<std::string>("topic", "charge_status", "std_msgs/UInt8 topic, relative"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void onStatus(std_msgs::msg::UInt8::ConstSharedPtr msg);
  void fail(const std::string & msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_;

  // The callback runs on the tick's thread (spin_some), so no lock.
  bool running_{false};
  std::optional<uint8_t> latest_;
  DockingCheck check_;
  DockingCheck::Verdict verdict_{DockingCheck::Verdict::kWaiting};
  std::string seen_;  // the values received during the run, for the log
  std::chrono::steady_clock::time_point start_;
  std::chrono::steady_clock::time_point deadline_;
};

}  // namespace syncai_behavior_tree

#endif  // SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__WAIT_FOR_DOCKING_HPP_
