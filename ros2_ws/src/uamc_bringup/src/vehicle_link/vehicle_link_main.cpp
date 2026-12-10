#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "vehicle_link_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<uamc::vehicle_link::VehicleLinkNode>();
  rclcpp::spin(node);
  node->shutdown();
  rclcpp::shutdown();
  return 0;
}
