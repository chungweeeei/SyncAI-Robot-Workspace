#ifndef SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__START_CHARGE_SERVICE_HPP_
#define SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__START_CHARGE_SERVICE_HPP_

#include <memory>
#include <string>

#include "drdds/srv/std_srv_int32.hpp"
#include "syncai_behavior_tree/bt_service_node.hpp"

namespace syncai_behavior_tree
{

/**
 * @brief Calls the Lynx M20's own `/CHARGE` (`drdds/srv/StdSrvInt32`, the
 * vendor's absolute name on its DDS domain): the robot's own docking, from
 * about 1 m in front of the dock, facing it.
 *
 * `result` 1 means the robot took the command, not that it docked: how the
 * docking goes is driver_manager's `charge_status`, which WaitForDocking
 * reads. Any other result is FAILURE; a silent server is unattributed.
 *
 * /CHARGE is waited for at the first tick, not at tree load: the M20's move
 * and patrol trees hold Undock behind IsDocked, and a navigation off the
 * charger must not need the vendor's service.
 */
class StartChargeService : public BtServiceNode<drdds::srv::StdSrvInt32>
{
public:
  StartChargeService(const std::string & service_node_name, const BT::NodeConfiguration & conf);

  void on_tick() override;

  BT::NodeStatus on_completion(
    std::shared_ptr<drdds::srv::StdSrvInt32::Response> response) override;

  void on_timeout() override;

  void on_server_unavailable() override;

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<int>("command", 1, "/CHARGE's command; 1 starts the docking")});
  }
};

/**
 * @brief The same call with `command` 0: the M20 leaves its dock by itself
 * (stands up, walks about 1.5 m out; robot01, 2026-11-30). Its own type so
 * that a tree cannot dock by leaving `command` out, and so that a refusal
 * reads as an undocking failure; WaitForUndocking follows it.
 */
class UndockService : public StartChargeService
{
public:
  using StartChargeService::StartChargeService;

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<int>("command", 0, "/CHARGE's command; 0 leaves the dock")});
  }
};

}  // namespace syncai_behavior_tree

#endif  // SYNCAI_BEHAVIOR_TREE__PLUGINS__ACTION__START_CHARGE_SERVICE_HPP_
