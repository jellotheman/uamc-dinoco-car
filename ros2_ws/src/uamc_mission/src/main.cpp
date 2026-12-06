#include "uamc_mission/practice_mission.hpp"

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto mission = uamc::make_practice_mission(rclcpp::NodeOptions());
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
  executor.add_node(mission);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
