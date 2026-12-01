#include "syncai_behavior_tree/plugins/condition/is_docked_condition.hpp"

#include <chrono>
#include <string>

#include "syncai_behavior_tree/blackboard_keys.hpp"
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

std::optional<uint8_t> IsDockedCondition::readStatus()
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
  return latest_;
}

BT::NodeStatus IsDockedCondition::tick()
{
  readStatus();
  const bool docked = latest_ && DockingCheck::isDocked(*latest_);
  if (docked) {
    RCLCPP_INFO(
      node_->get_logger(), "[IsDocked] on the dock (%s %u: %s)", sub_->get_topic_name(),
      static_cast<unsigned>(*latest_), DockingCheck::name(*latest_));
  }
  return docked ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::NodeStatus DockStateSettledCondition::tick()
{
  const auto status = readStatus();
  if (!status || !DockingCheck::isUnsettled(*status)) {
    return BT::NodeStatus::SUCCESS;
  }
  const std::string detail = std::string(sub_->get_topic_name()) + " " +
                             std::to_string(static_cast<unsigned>(*status)) + ": " +
                             DockingCheck::name(*status);
  RCLCPP_ERROR(node_->get_logger(), "[DockStateSettled] refusing the goal (%s)", detail.c_str());
  // As BtServiceNode::report_failure(): the navigator maps the node name to DOCK_FAILED
  auto bb = config().blackboard;
  bb->set<std::string>(blackboard_keys::kFailedNode, registrationName());
  bb->set<std::string>(blackboard_keys::kFailureMsg, detail);
  bb->set<uint16_t>(blackboard_keys::kFailureCode, 0);
  return BT::NodeStatus::FAILURE;
}

}  // namespace syncai_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<syncai_behavior_tree::IsDockedCondition>("IsDocked");
  factory.registerNodeType<syncai_behavior_tree::DockStateSettledCondition>("DockStateSettled");
}
