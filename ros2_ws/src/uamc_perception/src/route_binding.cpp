#include "route_binding.hpp"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "uamc_course/course_route.hpp"

namespace uamc
{
using uamc_interfaces::msg::RouteProgress;

RouteBinding::RouteBinding(rclcpp::Node & node, bool route_landmarks)
{
  const auto setup = uamc_course::declare_route_setup(node);
  max_progress_age_s_ = node.declare_parameter<double>("route_progress_max_age_s", 1.0);
  if (route_landmarks) {
    route_id_ = node.declare_parameter<std::string>("route_id", "route");
  }
  if (!setup) {
    return;
  }
  auto route = uamc_course::build_course_route(*setup);
  course_revision_ = route.course->revision();
  route_length_m_ = route.path->length();
  course_ = std::move(route.course);
  binder_ = std::make_unique<LandmarkBinder>(course_, std::move(route.path));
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

std::optional<double> RouteBinding::landmark_route_s(
  const rclcpp::Time & stamp, const rclcpp::Time & arm_stamp) const
{
  if (!binder_ || !progress_ || route_id_.empty() || progress_->route_id != route_id_ ||
    progress_->course_revision != course_revision_ || progress_->header.frame_id != "map" ||
    progress_->header.stamp.sec < 0 || !std::isfinite(progress_->route_s_m) ||
    progress_->route_s_m < 0.0 || progress_->route_s_m > route_length_m_ ||
    (progress_->status != RouteProgress::ACQUIRING && progress_->status != RouteProgress::LOCALISED &&
    progress_->status != RouteProgress::DEAD_RECKONING))
  {
    return std::nullopt;
  }
  const rclcpp::Time prior(progress_->header.stamp);
  if (stamp <= arm_stamp || prior <= arm_stamp ||
    !(std::abs((stamp - prior).seconds()) <= max_progress_age_s_))
  {
    return std::nullopt;
  }
  return progress_->route_s_m;
}

}  // namespace uamc
