#ifndef UAMC_AUTHORITY__MOTION_AUTHORITY_HPP_
#define UAMC_AUTHORITY__MOTION_AUTHORITY_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"

namespace uamc
{
// Construct the independent motion gate with the supplied ROS node options.
// The caller owns and spins the returned node. Configuration and observable
// authority behavior are described in the package README.
std::shared_ptr<rclcpp::Node> make_motion_authority(const rclcpp::NodeOptions & options);
}  // namespace uamc

#endif  // UAMC_AUTHORITY__MOTION_AUTHORITY_HPP_
