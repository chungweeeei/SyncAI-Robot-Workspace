#ifndef SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__START_CHARGE_SERVICE_HPP_
#define SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__START_CHARGE_SERVICE_HPP_

#include <memory>
#include <string>

#include "std_srvs/srv/trigger.hpp"
#include "syncai_behavior_tree/bt_service_node.hpp"

namespace syncai_behavior_tree
{

/**
 * @brief Calls syncai_driver_manager's `start_charge` (std_srvs/Trigger):
 * the robot's own docking, for a robot that docks itself (the Lynx M20).
 *
 * `success` means the command left (driver_manager answers on sending);
 * how the docking goes is on `charge_status`, which WaitForDocking reads.
 * A refusal (LOCKED, a robot with no docking of its own) is FAILURE with
 * the driver's message; a silent driver is unattributed, as SetMotionKey's.
 */
class StartChargeService : public BtServiceNode<std_srvs::srv::Trigger>
{
public:
  StartChargeService(const std::string & service_node_name, const BT::NodeConfiguration & conf);

  void on_tick() override;

  BT::NodeStatus on_completion(std::shared_ptr<std_srvs::srv::Trigger::Response> response) override;

  void on_timeout() override;

  static BT::PortsList providedPorts() { return providedBasicPorts({}); }
};

}  // namespace syncai_behavior_tree

#endif  // SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__START_CHARGE_SERVICE_HPP_
