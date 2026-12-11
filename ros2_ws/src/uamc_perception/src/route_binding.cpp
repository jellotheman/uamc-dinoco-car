#include "route_binding.hpp"

#include <string>
#include <utility>
#include <vector>

#include "uamc_course/course_route.hpp"

namespace uamc
{
using uamc_interfaces::msg::RouteProgress;

RouteBinding::RouteBinding(rclcpp::Node & node)
{
  const auto setup = uamc_course::declare_route_setup(node);
  max_progress_age_s_ = node.declare_parameter<double>("route_progress_max_age_s", 1.0);
  if (!setup) {
    return;
  }
  auto route = uamc_course::build_course_route(*setup);
  binder_ = std::make_unique<LandmarkBinder>(std::move(route.course), std::move(route.path));
  subscription_ = node.create_subscription<RouteProgress>(
    "/localization/route_progress", 5,
    [this](RouteProgress::ConstSharedPtr message) {progress_ = std::move(message);});
}

std::optional<double> RouteBinding::route_s(const rclcpp::Time & stamp) const
{
  if (!binder_ || !progress_ ||
    (progress_->status != RouteProgress::LOCALISED && progress_->status != RouteProgress::DEAD_RECKONING))
  {
    return std::nullopt;
  }
  const double age = std::abs((stamp - rclcpp::Time(progress_->header.stamp)).seconds());
  return age <= max_progress_age_s_ ? std::optional<double>(progress_->route_s_m) : std::nullopt;
}

}  // namespace uamc
