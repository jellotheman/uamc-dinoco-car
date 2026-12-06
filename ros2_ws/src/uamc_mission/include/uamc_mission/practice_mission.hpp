#ifndef UAMC_MISSION__PRACTICE_MISSION_HPP_
#define UAMC_MISSION__PRACTICE_MISSION_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"

namespace uamc
{
// Construct the practice mission node with the supplied ROS node options.
// The caller owns and spins the returned node. Configuration and observable
// run behavior are described in the package README.
std::shared_ptr<rclcpp::Node> make_practice_mission(const rclcpp::NodeOptions & options);
}  // namespace uamc

#endif  // UAMC_MISSION__PRACTICE_MISSION_HPP_
