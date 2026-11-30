#include "syncai_behavior_tree/plugins/action/wait_for_docking.hpp"

#include <chrono>
#include <cmath>
#include <string>

#include "syncai_behavior_tree/blackboard_keys.hpp"

namespace syncai_behavior_tree
{

namespace
{

double secondsSince(std::chrono::steady_clock::time_point t0)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

std::string describe(uint8_t value)
{
  return std::to_string(value) + " (" + DockingCheck::name(value) + ")";
}

}  // namespace

WaitForDocking::WaitForDocking(
  const std::string & name, const BT::NodeConfiguration & conf, bool undock)
: BT::StatefulActionNode(name, conf),
  undock_(undock),
  tag_(undock ? "[WaitForUndocking]" : "[WaitForDocking]")
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  callback_group_ =
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());

  std::string topic = "charge_status";
  getInput("topic", topic);
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  // Transient local to get the latched value; reliable, as driver_manager publishes it.
  sub_ = node_->create_subscription<std_msgs::msg::UInt8>(
    topic, rclcpp::QoS(10).reliable().transient_local(),
    [this](std_msgs::msg::UInt8::ConstSharedPtr msg) { onStatus(msg); }, options);
}

BT::NodeStatus WaitForDocking::onStart()
{
  int timeout_ms = 0;
  getInput("timeout", timeout_ms);
  if (timeout_ms <= 0) {
    fail(std::string(tag_) + " timeout must be > 0");
    return BT::NodeStatus::FAILURE;
  }

  // Take what arrived while idle: only the latest value matters, and only as
  // the run's starting point (docking_check.hpp).
  running_ = false;
  callback_group_executor_.spin_some(std::chrono::nanoseconds(0));

  seen_.clear();
  outcome_ = startCheck();
  const std::string from = latest_ ? describe(*latest_) : std::string("nothing received");
  RCLCPP_INFO(
    node_->get_logger(), "%s waiting on %s, starting from %s", tag_, sub_->get_topic_name(),
    from.c_str());
  running_ = true;
  start_ = std::chrono::steady_clock::now();
  deadline_ = start_ + std::chrono::milliseconds(timeout_ms);
  return onRunning();
}

BT::NodeStatus WaitForDocking::onRunning()
{
  callback_group_executor_.spin_some(std::chrono::nanoseconds(0));
  if (outcome_ == Outcome::kDone) {
    running_ = false;
    RCLCPP_INFO(
      node_->get_logger(), "%s %s after %.1f s (seen: %s)", tag_,
      undock_ ? "off the dock" : "charging", secondsSince(start_),
      seen_.empty() ? "no change" : seen_.c_str());
    return BT::NodeStatus::SUCCESS;
  }
  if (outcome_ == Outcome::kFailed) {
    running_ = false;
    fail(
      std::string("the robot reported a failed ") + (undock_ ? "undocking" : "docking") +
      " after " +
      std::to_string(static_cast<int>(std::lround(secondsSince(start_)))) + " s (" +
      sub_->get_topic_name() + ": " + seen_ + ")");
    return BT::NodeStatus::FAILURE;
  }
  if (std::chrono::steady_clock::now() >= deadline_) {
    running_ = false;
    fail(
      std::string("the robot did not report ") + (undock_ ? "leaving the dock" : "charging") +
      " within " +
      std::to_string(static_cast<int>(std::lround(secondsSince(start_)))) + " s (" +
      sub_->get_topic_name() + ": " + (seen_.empty() ? std::string("no change") : seen_) +
      "; last " + (latest_ ? describe(*latest_) : std::string("nothing received")) + ")");
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

void WaitForDocking::onHalted()
{
  // The subscription stays; values only update latest_ until the next onStart().
  running_ = false;
}

void WaitForDocking::onStatus(std_msgs::msg::UInt8::ConstSharedPtr msg)
{
  latest_ = msg->data;
  if (!running_ || outcome_ != Outcome::kWaiting) {
    return;
  }
  seen_ += (seen_.empty() ? "" : " -> ") + describe(msg->data);
  RCLCPP_INFO(node_->get_logger(), "%s %s", tag_, describe(msg->data).c_str());
  outcome_ = addToCheck(msg->data);
}

WaitForDocking::Outcome WaitForDocking::startCheck()
{
  const bool has = latest_.has_value();
  const uint8_t value = latest_.value_or(0);
  if (undock_) {
    switch (undock_check_.start(has, value)) {
      case UndockingCheck::Verdict::kUndocked:
        return Outcome::kDone;
      case UndockingCheck::Verdict::kFailed:
        return Outcome::kFailed;
      default:
        return Outcome::kWaiting;
    }
  }
  switch (dock_check_.start(has, value)) {
    case DockingCheck::Verdict::kCharging:
      return Outcome::kDone;
    case DockingCheck::Verdict::kFailed:
      return Outcome::kFailed;
    default:
      return Outcome::kWaiting;
  }
}

WaitForDocking::Outcome WaitForDocking::addToCheck(uint8_t value)
{
  if (undock_) {
    switch (undock_check_.add(value)) {
      case UndockingCheck::Verdict::kUndocked:
        return Outcome::kDone;
      case UndockingCheck::Verdict::kFailed:
        return Outcome::kFailed;
      default:
        return Outcome::kWaiting;
    }
  }
  switch (dock_check_.add(value)) {
    case DockingCheck::Verdict::kCharging:
      return Outcome::kDone;
    case DockingCheck::Verdict::kFailed:
      return Outcome::kFailed;
    default:
      return Outcome::kWaiting;
  }
}

void WaitForDocking::fail(const std::string & msg)
{
  RCLCPP_ERROR(node_->get_logger(), "%s %s", tag_, msg.c_str());
  // report_failure()'s contract, as WaitForCharging::fail().
  config().blackboard->set<std::string>(  // NOLINT
    blackboard_keys::kFailedNode, registrationName());
  config().blackboard->set<std::string>(blackboard_keys::kFailureMsg, msg);  // NOLINT
}

}  // namespace syncai_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<syncai_behavior_tree::WaitForDocking>("WaitForDocking");
  factory.registerNodeType<syncai_behavior_tree::WaitForUndocking>("WaitForUndocking");
}
