#include "motion_authority.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(uamc::make_motion_authority(rclcpp::NodeOptions{}));
  rclcpp::shutdown();
  return 0;
}
