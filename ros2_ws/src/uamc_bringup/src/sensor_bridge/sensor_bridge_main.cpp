#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "sensor_bridge_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<uamc::sensor_bridge::SensorBridgeNode>();
  rclcpp::spin(node);
  node->shutdown();
  rclcpp::shutdown();
  return 0;
}
