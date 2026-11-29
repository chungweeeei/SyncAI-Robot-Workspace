#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "syncai_pointlio/pointlio_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // Two threads, one per callback group: the node's constructor has why the
  // sensor subscriptions have a group of their own, and resetCB why the timer
  // and it must share the other. More threads would buy nothing: both groups
  // are MutuallyExclusive, so a third has nothing it is allowed to run.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  // The node refuses to start on parameters it cannot run on (a sensor key
  // left unset, a value with no meaning, one of the wrong type) by throwing
  // from its constructor. Caught here so that the pane's log ends on the
  // reason, in one FATAL, and the process on exit code 1 -- uncaught, it was
  // "terminate called after throwing" and an abort.
  std::shared_ptr<syncai_pointlio::PointLIONode> node;
  try {
    node = std::make_shared<syncai_pointlio::PointLIONode>();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("pointlio_node"), "pointlio_node did not start: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
