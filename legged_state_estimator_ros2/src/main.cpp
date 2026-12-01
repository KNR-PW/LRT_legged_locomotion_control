#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <legged_state_estimator_ros2/LeggedStateEstimatorNode.hpp>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  using namespace legged_state_estimator_ros2;

  auto leggedStateEstimatorNode = std::make_shared<LeggedStateEstimatorNode>();

  // Sensor callbacks, timer and lifecycle transitions are in the default mutually exclusive
  // callback group (one at a time), planar terrain is processed in parallel in its own group
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);

  executor.add_node(leggedStateEstimatorNode->get_node_base_interface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}