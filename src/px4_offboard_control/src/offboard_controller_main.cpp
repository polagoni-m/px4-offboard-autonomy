// Standalone executable for the offboard controller lifecycle node.
//
// A single-threaded executor is used on purpose: the node's callbacks
// (three PX4 subscriptions and one control timer) are short, they share
// state, and running them on one thread removes the need for locking. The
// measured control-loop period and MPC solve times in results/ show that
// the single thread keeps up with the 50 Hz loop.
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "px4_offboard_control/offboard_controller_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<px4_offboard_control::OffboardControllerNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
