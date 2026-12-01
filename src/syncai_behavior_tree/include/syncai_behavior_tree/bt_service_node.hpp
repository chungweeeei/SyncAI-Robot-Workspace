#ifndef SYNCAI_BEHAVIOR_TREE__BT_SERVICE_NODE_HPP_
#define SYNCAI_BEHAVIOR_TREE__BT_SERVICE_NODE_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "syncai_behavior_tree/blackboard_keys.hpp"
#include "syncai_behavior_tree/bt_conversions.hpp"

namespace syncai_behavior_tree
{
using namespace std::chrono_literals;

/**
 * @brief Abstract class representing a service based BT node
 * @tparam ServiceT Type of service
 * @details ActionNodeBase means no scaffolding from the BehaviorTree framework: tick() + halt()
 *          are hand-written here. The template<class ServiceT> is what lets this one class
 *          build BT nodes for different service types.
 */
template <class ServiceT>
class BtServiceNode : public BT::ActionNodeBase
{
public:
  /**
   * @brief A syncai_behavior_tree::BtServiceNode constructor
   * @param service_node_name BT node name
   * @param conf BT node configuration
   * @param service_name Optional service name this node creates a client for instead of from input port
   * @param wait_at_load false: do not require the server when the tree is loaded, wait for it
   * (up to wait_for_service_timeout) only when the node is first ticked, for a server that only
   * a rarely taken branch needs
   */
  BtServiceNode(
    const std::string & service_node_name, const BT::NodeConfiguration & conf,
    const std::string & service_name = "", bool wait_at_load = true)
  : BT::ActionNodeBase(service_node_name, conf),
    service_name_(service_name),
    service_node_name_(service_node_name),
    wait_at_load_(wait_at_load)
  {
    // config() is inherited from BT::TreeNode and returns this node's NodeConfiguration, i.e.
    // the conf the constructor received.
    // The ->template here tells the compiler that the get<> called on the blackboard inside
    // that NodeConfiguration is a member template, because blackboard is a Blackboard::Ptr
    // (a pointer to a template class) and we are inside a class template.
    // - Get rclcpp::Node shared pointer from the blackboard
    node_ = config().blackboard->template get<rclcpp::Node::SharedPtr>("node");
    callback_group_ =
      node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());

    // Get the required items from the blackboard
    auto bt_loop_duration =
      config().blackboard->template get<std::chrono::milliseconds>("bt_loop_duration");

    // Total budget for the whole service call (from sending the request until giving up)
    server_timeout_ =
      config().blackboard->template get<std::chrono::milliseconds>("server_timeout");
    getInput<std::chrono::milliseconds>("server_timeout", server_timeout_);
    wait_for_service_timeout_ =
      config().blackboard->template get<std::chrono::milliseconds>("wait_for_service_timeout");

    // How long a single tick may spin at most. A tick must not block the tree thread forever,
    // or the run() loop stops turning (no cancel check, no onLoop). So each tick spends at most
    // half a loop period waiting; if nothing arrives it returns RUNNING and retries next round.
    max_timeout_ = std::chrono::duration_cast<std::chrono::milliseconds>(bt_loop_duration * 0.5);

    // Now that we have node_ to use, register the service client for this BT service
    getInput("service_name", service_name_);
    service_client_ = node_->create_client<ServiceT>(
      service_name_, rclcpp::ServicesQoS().get_rmw_qos_profile(), callback_group_);

    // Make a request for the service without parameter
    request_ = std::make_shared<typename ServiceT::Request>();

    if (!wait_at_load_) {
      return;
    }

    // Make sure the server is actually there before continuing
    RCLCPP_DEBUG(
      node_->get_logger(), "[BTServiceNode][%s] Waiting for \"%s\" service", __func__,
      service_name_.c_str());
    if (!service_client_->wait_for_service(wait_for_service_timeout_)) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "[BTServiceNode][%s] \"%s\" service server not available after waiting for %.2fs", __func__,
        service_name_.c_str(), wait_for_service_timeout_.count() / 1000.0);
      throw std::runtime_error("Service server " + service_name_ + " not available");
    }

    RCLCPP_DEBUG(
      node_->get_logger(), "[BTServiceNode][%s] \"%s\" BtServiceNode initialized", __func__,
      service_node_name_.c_str());
  }

  // C++11 syntax: explicitly delete the default (no-argument) constructor
  BtServiceNode() = delete;

  virtual ~BtServiceNode() {}

  /**
   * @brief Any subclass of BtServiceNode that accepts parameters must provide a
   * providedPorts method and call providedBasicPorts in it.
   * @param addition Additional ports to add to BT port list
   * @return BT::PortsList Containing basic ports along with node-specific ports
   */
  static BT::PortsList providedBasicPorts(BT::PortsList addition)
  {
    BT::PortsList basic = {
      BT::InputPort<std::string>("service_name", "please_set_service_name_in_BT_Node"),
      BT::InputPort<std::chrono::milliseconds>("server_timeout")};
    basic.insert(addition.begin(), addition.end());

    return basic;
  }

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing basic ports along with node-specific ports
   */
  static BT::PortsList providedPorts() { return providedBasicPorts({}); }

  /**
   * @brief The main override required by a BT service
   * @return BT::NodeStatus Status of tick execution
   */
  BT::NodeStatus tick() override
  {
    // check whether request send or not
    if (!request_sent_) {
      if (!wait_at_load_) {
        auto status = wait_for_server();
        if (status != BT::NodeStatus::SUCCESS) {
          return status;
        }
      }

      // reset the flag to send the request or not,
      // allowing the user the option to set it in on_tick
      should_send_request_ = true;

      // user defined callback, may modify "should_send_request_".
      on_tick();

      if (!should_send_request_) {
        return BT::NodeStatus::FAILURE;
      }

      // store service future result handle into future_result variable
      future_result_ = service_client_->async_send_request(request_).share();
      sent_time_ = node_->now();
      request_sent_ = true;
    }
    return check_future();
  }

  /**
   * @brief The other (optional) override required by a BT service.
   */
  void halt() override
  {
    request_sent_ = false;
    server_wait_started_ = false;
    setStatus(BT::NodeStatus::IDLE);
  }

  // The business logic a BtServiceNode subclass actually has to implement is these three hooks:
  // - on_tick()               // fill in the request (read ports / blackboard into the service
  //                           // request), or set should_send_request_ = false to skip sending
  // - on_completion()         // handle the service response (check the result, write back to
  //                           // the blackboard) and return the final SUCCESS / FAILURE
  // - on_wait_for_result()    // what to do on each timeout while waiting for the response

  /**
   * @brief Function to perform some user-defined operation on tick
   * Fill in service request with information if necessary
   */
  virtual void on_tick() {}

  /**
   * @brief Function to perform some user-defined operation upon successful
   * completion of the service. Could put a value on the blackboard.
   * @param response can be used to get the result of the service call in the BT Node.
   * @return BT::NodeStatus Returns SUCCESS by default, user may override to return another value
   */
  virtual BT::NodeStatus on_completion(std::shared_ptr<typename ServiceT::Response> /*response*/)
  {
    return BT::NodeStatus::SUCCESS;
  }

  /**
   * @brief Function to perform some user-defined operation after a timeout waiting
   * for a result that hasn't been received yet
   */
  virtual void on_wait_for_result() {}

  /**
   * @brief Called once when server_timeout_ runs out with no response, just
   * before tick() returns FAILURE. Empty by default ON PURPOSE: the
   * ClearEntireCostmap nodes must stay silent on a timeout (move.xml's header
   * -- one only runs because an action node just failed, and a write here
   * would replace that node's attribution with one that maps to UNKNOWN). A
   * node whose timeout IS the failure overrides it to call report_failure().
   */
  virtual void on_timeout() {}

  /**
   * @brief Called once when a node built with wait_at_load = false gives up
   * waiting for its server, just before tick() returns FAILURE. Empty by
   * default, like on_timeout().
   */
  virtual void on_server_unavailable() {}

  /**
   * @brief Check the future and decide the status of BT
   * @return BT::NodeStatus SUCCESS if future complete before timeout, FAILURE otherwise
   */
  virtual BT::NodeStatus check_future()
  {
    auto elapsed = (node_->now() - sent_time_).template to_chrono<std::chrono::milliseconds>();
    auto remaining = server_timeout_ - elapsed;

    if (remaining > std::chrono::milliseconds(0)) {
      auto timeout = remaining > max_timeout_ ? max_timeout_ : remaining;

      // Actively drive the executor to process events so the response turns into a ready future
      rclcpp::FutureReturnCode rc;
      rc = callback_group_executor_.spin_until_future_complete(future_result_, timeout);
      if (rc == rclcpp::FutureReturnCode::SUCCESS) {
        request_sent_ = false;
        BT::NodeStatus status = on_completion(future_result_.get());
        return status;
      }

      if (rc == rclcpp::FutureReturnCode::TIMEOUT) {
        on_wait_for_result();
        elapsed = (node_->now() - sent_time_).template to_chrono<std::chrono::milliseconds>();
        if (elapsed < server_timeout_) {
          return BT::NodeStatus::RUNNING;
        }
      }
    }

    RCLCPP_WARN(
      node_->get_logger(), "[BTServiceNode][%s] Node timed out while executing service call to %s.",
      __func__, service_name_.c_str());
    on_timeout();
    request_sent_ = false;
    return BT::NodeStatus::FAILURE;
  }

protected:
  /**
   * @brief The tick-time wait of a node built with wait_at_load = false. Spins
   * at most max_timeout_ per tick (RUNNING meanwhile), so the tree keeps
   * turning while the server is discovered.
   * @return SUCCESS once the server is up, RUNNING while waiting, FAILURE when
   * wait_for_service_timeout_ ran out
   */
  BT::NodeStatus wait_for_server()
  {
    if (service_client_->service_is_ready()) {
      server_wait_started_ = false;
      return BT::NodeStatus::SUCCESS;
    }
    if (!server_wait_started_) {
      server_wait_started_ = true;
      server_wait_start_ = node_->now();
    }
    if (service_client_->wait_for_service(max_timeout_)) {
      server_wait_started_ = false;
      return BT::NodeStatus::SUCCESS;
    }
    auto waited =
      (node_->now() - server_wait_start_).template to_chrono<std::chrono::milliseconds>();
    if (waited < wait_for_service_timeout_) {
      return BT::NodeStatus::RUNNING;
    }
    server_wait_started_ = false;
    RCLCPP_ERROR(
      node_->get_logger(),
      "[BTServiceNode][%s] \"%s\" service server not available after waiting for %.2fs", __func__,
      service_name_.c_str(), wait_for_service_timeout_.count() / 1000.0);
    on_server_unavailable();
    return BT::NodeStatus::FAILURE;
  }

  /**
   * @brief Function to increment recovery count on blackboard if this node wraps a recovery
   */
  void increment_recovery_count()
  {
    int recovery_count = 0;
    config().blackboard->template get<int>("number_recoveries", recovery_count);  // NOLINT
    recovery_count += 1;
    config().blackboard->template set<int>("number_recoveries", recovery_count);  // NOLINT
  }

  /**
   * @brief Record on the blackboard that this node failed, for the navigator
   * to turn into an action result (syncai_task_runner reads the keys in
   * goalCompleted()). A copy of BtActionNode::report_failure() rather than a
   * shared helper: the two bases have no common ancestor below
   * BT::ActionNodeBase, and a free function would need the blackboard handed
   * in at every call site. Same semantics -- last writer wins, see
   * blackboard_keys.hpp -- and the same two rules: registrationName(), not
   * name(), and `attributed = false` when the failure says nothing about the
   * stage (the service never answered).
   * @param msg technical detail; the navigator prefixes the operator sentence
   * @param attributed false when the failure cannot be blamed on a stage
   */
  void report_failure(const std::string & msg, bool attributed = true)
  {
    config().blackboard->template set<std::string>(
      blackboard_keys::kFailedNode, attributed ? registrationName() : std::string());
    config().blackboard->template set<std::string>(blackboard_keys::kFailureMsg, msg);
    // No service here returns a finer code; written so the code always
    // belongs to the same failure as the node name.
    config().blackboard->template set<uint16_t>(blackboard_keys::kFailureCode, 0);
  }

  std::string service_name_, service_node_name_;
  typename std::shared_ptr<rclcpp::Client<ServiceT>> service_client_;
  std::shared_ptr<typename ServiceT::Request> request_;

  // The node that will be used for any ROS operations
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;

  // The timeout value while to use in the tick loop while waiting for
  // a result from the server
  std::chrono::milliseconds server_timeout_;

  // The timeout value for BT loop execution
  std::chrono::milliseconds max_timeout_;

  // The timeout value for waiting for a service to response
  std::chrono::milliseconds wait_for_service_timeout_;

  // To track the server response when a new request is sent
  std::shared_future<typename ServiceT::Response::SharedPtr> future_result_;
  bool request_sent_{false};
  rclcpp::Time sent_time_;

  // Can be set in on_tick or on_wait_for_result to indicate if a request should be sent.
  bool should_send_request_;

  // See the constructor's wait_at_load; the start of a tick-time wait
  bool wait_at_load_{true};
  bool server_wait_started_{false};
  rclcpp::Time server_wait_start_;
};
}  // namespace syncai_behavior_tree

#endif  // SYNCAI_BEHAVIOR_TREE__BT_SERVICE_NODE_HPP_