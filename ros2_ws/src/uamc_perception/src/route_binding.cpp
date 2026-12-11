#include "route_binding.hpp"

#include <string>
#include <utility>
#include <vector>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"

namespace uamc
{
using uamc_interfaces::msg::RouteProgress;

RouteBinding::RouteBinding(rclcpp::Node & node)
{
  const auto graph = node.declare_parameter<std::string>("graph_file", "");
  const auto overlay = node.declare_parameter<std::string>("overlay_file", "");
  const auto start = node.declare_parameter<std::string>("route_start_id", "");
  const auto via = node.declare_parameter("route_via", std::vector<std::string>{});
  const auto to = node.declare_parameter<std::string>("route_to", "");
  max_progress_age_s_ = node.declare_parameter<double>("route_progress_max_age_s", 1.0);
  if (graph.empty() || overlay.empty()) {
    return;
  }
  auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(graph), uamc_course::load_overlay_file(overlay));
  std::shared_ptr<const uamc_course::ArcLengthPath> route =
    uamc_course::plan_route_reference(*course, start, via, to);
  binder_ = std::make_unique<LandmarkBinder>(std::move(course), std::move(route));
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
