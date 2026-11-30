#ifndef SYNCAI_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_DOCKED_CONDITION_HPP_
#define SYNCAI_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_DOCKED_CONDITION_HPP_

#include <chrono>
#include <optional>
#include <string>

#include "behaviortree_cpp_v3/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace syncai_behavior_tree
{

/**
 * @brief SUCCESS while a robot that docks itself is on its dock, by the
 * latched `charge_status` (DockingCheck::isDocked: charging, or on the
 * contacts and not charging); FAILURE otherwise, and when nothing has been
 * received — a robot with no `charge_status` (the G23) is never docked.
 *
 * The subscription is made with the tree, so the first tick after a tree is
 * loaded may come before the latched value: that tick waits up to
 * `wait_for_status` ms for it (once per tree load).
 */
class IsDockedCondition : public BT::ConditionNode
{
public:
  IsDockedCondition(const std::string & name, const BT::NodeConfiguration & conf);

  IsDockedCondition() = delete;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("topic", "charge_status", "std_msgs/UInt8 topic, relative"),
      BT::InputPort<int>(
        "wait_for_status", 1000, "Milliseconds to wait for a first value before FAILURE"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_;
  std::optional<uint8_t> latest_;  // written on the tick's thread (spin), no lock
};

}  // namespace syncai_behavior_tree

#endif  // SYNCAI_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_DOCKED_CONDITION_HPP_
