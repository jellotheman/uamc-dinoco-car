#include <memory>

#include "course_matcher_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uamc_localization::CourseMatcher>());
  rclcpp::shutdown();
  return 0;
}
