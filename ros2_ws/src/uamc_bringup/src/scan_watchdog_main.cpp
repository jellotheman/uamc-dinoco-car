#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "scan_watchdog.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uamc::bringup::ScanWatchdog>());
  rclcpp::shutdown();
  return 0;
}
