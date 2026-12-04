#ifndef UAMC_AUTHORITY__MOTION_AUTHORITY_HPP_
#define UAMC_AUTHORITY__MOTION_AUTHORITY_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"

namespace uamc
{
std::shared_ptr<rclcpp::Node> make_motion_authority(const rclcpp::NodeOptions & options);
}  // namespace uamc

#endif  // UAMC_AUTHORITY__MOTION_AUTHORITY_HPP_
