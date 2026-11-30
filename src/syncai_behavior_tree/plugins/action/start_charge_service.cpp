#include "syncai_behavior_tree/plugins/action/start_charge_service.hpp"

#include <memory>
#include <string>

namespace syncai_behavior_tree
{

StartChargeService::StartChargeService(
  const std::string & service_node_name, const BT::NodeConfiguration & conf)
: BtServiceNode<std_srvs::srv::Trigger>(service_node_name, conf, "start_charge")
{
}

void StartChargeService::on_tick()
{
  RCLCPP_INFO(
    node_->get_logger(), "[StartChargeService][%s] calling %s", __func__, service_name_.c_str());
}

BT::NodeStatus StartChargeService::on_completion(
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (!response->success) {
    RCLCPP_ERROR(
      node_->get_logger(), "[StartChargeService][%s] %s refused: %s", __func__,
      service_name_.c_str(), response->message.c_str());
    report_failure(service_name_ + ": " + response->message);
    return BT::NodeStatus::FAILURE;
  }
  RCLCPP_INFO(
    node_->get_logger(), "[StartChargeService][%s] %s: %s", __func__, service_name_.c_str(),
    response->message.c_str());
  return BT::NodeStatus::SUCCESS;
}

void StartChargeService::on_timeout()
{
  report_failure(
    service_name_ + " did not answer within " + std::to_string(server_timeout_.count()) + " ms",
    /*attributed=*/false);
}

}  // namespace syncai_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<syncai_behavior_tree::StartChargeService>("StartCharge");
}
