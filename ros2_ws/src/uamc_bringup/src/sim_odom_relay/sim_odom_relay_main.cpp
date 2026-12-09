#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "sim_odom_relay_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uamc::bringup::SimOdomRelay>());
  rclcpp::shutdown();
  return 0;
}
