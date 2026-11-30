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
  WaitForDocking(const std::string & name, const BT::NodeConfiguration & conf)
  : WaitForDocking(name, conf, false)
  {
  }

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

protected:
  /// `undock`: WaitForUndocking's run, judged by UndockingCheck
  WaitForDocking(const std::string & name, const BT::NodeConfiguration & conf, bool undock);

private:
  enum class Outcome { kWaiting, kDone, kFailed };

  Outcome startCheck();
  Outcome addToCheck(uint8_t value);
  void onStatus(std_msgs::msg::UInt8::ConstSharedPtr msg);
  void fail(const std::string & msg);

  const bool undock_;
  const char * tag_;  // the log prefix

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_;

  // The callback runs on the tick's thread (spin_some), so no lock.
  bool running_{false};
  std::optional<uint8_t> latest_;
  DockingCheck dock_check_;
  UndockingCheck undock_check_;
  Outcome outcome_{Outcome::kWaiting};
  std::string seen_;  // the values received during the run, for the log
  std::chrono::steady_clock::time_point start_;
  std::chrono::steady_clock::time_point deadline_;
};

/**
 * @brief RUNNING until a robot that left its dock on its own undock command
 * reports idle on `charge_status`, then SUCCESS; FAILURE on an error, on
 * going back onto the dock, or after `timeout` ms (UndockingCheck).
 */
class WaitForUndocking : public WaitForDocking
{
public:
  WaitForUndocking(const std::string & name, const BT::NodeConfiguration & conf)
  : WaitForDocking(name, conf, true)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<int>("timeout", 30000, "Milliseconds before giving up with FAILURE"),
      BT::InputPort<std::string>("topic", "charge_status", "std_msgs/UInt8 topic, relative"),
    };
  }
};

}  // namespace syncai_behavior_tree

#endif  // SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__WAIT_FOR_DOCKING_HPP_
