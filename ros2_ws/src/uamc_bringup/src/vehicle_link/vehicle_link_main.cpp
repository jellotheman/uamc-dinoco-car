#include <exception>
#include <iostream>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "vehicle_link_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 1;
  try {
    auto node = std::make_shared<uamc::vehicle_link::VehicleLinkNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    code = uamc::vehicle_link::run_until_stopped(node, executor);
  } catch (const std::exception & error) {
    // A constructor that failed has already stopped what it started.
    std::cerr << "vehicle_link: " << error.what() << "\n";
  } catch (...) {
    std::cerr << "vehicle_link: unexpected error\n";
  }
  rclcpp::shutdown();
  return code;
}
