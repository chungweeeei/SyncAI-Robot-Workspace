#include "syncai_behavior_tree/plugins/action/start_charge_service.hpp"

#include <memory>
#include <string>

namespace syncai_behavior_tree
{

namespace
{
// /CHARGE answers 1 when it takes the command (robot01, 2026-11-30)
constexpr int32_t kAccepted = 1;
}  // namespace

StartChargeService::StartChargeService(
  const std::string & service_node_name, const BT::NodeConfiguration & conf)
: BtServiceNode<drdds::srv::StdSrvInt32>(
    service_node_name, conf, "/CHARGE", /*wait_at_load=*/false)
{
}

void StartChargeService::on_tick()
{
  int command = -1;
  getInput("command", command);
  request_->command = command;
  RCLCPP_INFO(
    node_->get_logger(), "[%s] calling %s (command %d)", registrationName().c_str(),
    service_name_.c_str(), command);
}

BT::NodeStatus StartChargeService::on_completion(
  std::shared_ptr<drdds::srv::StdSrvInt32::Response> response)
{
  if (response->result != kAccepted) {
    RCLCPP_ERROR(
      node_->get_logger(), "[%s] %s refused: result %d", registrationName().c_str(),
      service_name_.c_str(), response->result);
    report_failure(service_name_ + ": result " + std::to_string(response->result));
    return BT::NodeStatus::FAILURE;
  }
  RCLCPP_INFO(
    node_->get_logger(), "[%s] %s accepted; follow charge_status", registrationName().c_str(),
    service_name_.c_str());
  return BT::NodeStatus::SUCCESS;
}

void StartChargeService::on_timeout()
{
  report_failure(
    service_name_ + " did not answer within " + std::to_string(server_timeout_.count()) + " ms",
    /*attributed=*/false);
}

void StartChargeService::on_server_unavailable()
{
  report_failure(service_name_ + " is not available (the robot's own charging service)");
}

}  // namespace syncai_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<syncai_behavior_tree::StartChargeService>("StartCharge");
  factory.registerNodeType<syncai_behavior_tree::UndockService>("Undock");
}
