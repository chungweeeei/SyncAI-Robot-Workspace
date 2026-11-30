#include "syncai_behavior_tree/plugins/condition/is_docked_condition.hpp"

#include <chrono>
#include <string>

#include "syncai_behavior_tree/docking_check.hpp"

namespace syncai_behavior_tree
{

IsDockedCondition::IsDockedCondition(const std::string & name, const BT::NodeConfiguration & conf)
: BT::ConditionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  callback_group_ =
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());

  std::string topic = "charge_status";
  getInput("topic", topic);
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  // Transient local for the latched value, as WaitForDocking
  sub_ = node_->create_subscription<std_msgs::msg::UInt8>(
    topic, rclcpp::QoS(10).reliable().transient_local(),
    [this](std_msgs::msg::UInt8::ConstSharedPtr msg) { latest_ = msg->data; }, options);
}

BT::NodeStatus IsDockedCondition::tick()
{
  callback_group_executor_.spin_some(std::chrono::nanoseconds(0));
  if (!latest_) {
    int wait_ms = 1000;
    getInput("wait_for_status", wait_ms);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(wait_ms);
    while (!latest_ && std::chrono::steady_clock::now() < deadline) {
      callback_group_executor_.spin_once(std::chrono::milliseconds(50));
    }
  }
  const bool docked = latest_ && DockingCheck::isDocked(*latest_);
  if (docked) {
    RCLCPP_INFO(
      node_->get_logger(), "[IsDocked] on the dock (%s %u: %s)", sub_->get_topic_name(),
      static_cast<unsigned>(*latest_), DockingCheck::name(*latest_));
  }
  return docked ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace syncai_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<syncai_behavior_tree::IsDockedCondition>("IsDocked");
}
