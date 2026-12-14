#pragma once

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

#include "uamc_assessment/angle.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"

namespace uamc_sim
{

inline void track_route_truth(const uamc_course::ArcLengthPath & route, double x, double y,
  std::optional<uamc_course::Projection> & position)
{
  auto projection = route.project(x, y, position ? position->s - 0.5 : 0.0,
      position ? position->s + 1.0 : 3.0);
  if (projection.distance > 1.0) {projection = route.project(x, y);}
  position = projection;
}

inline uamc_interfaces::msg::RouteProgress route_truth_message(
  const uamc_course::ArcLengthPath & route, const uamc_course::Projection & projection,
  const builtin_interfaces::msg::Time & stamp, double yaw)
{
  uamc_interfaces::msg::RouteProgress out;
  out.header.stamp = stamp;
  out.header.frame_id = "map";
  out.route_id = "route";
  out.route_s_m = projection.s;
  if (const auto edge = route.edge_offset_of_s(projection.s)) {
    out.edge_id = std::to_string(edge->first);
    out.s_m = edge->second;
  }
  out.d_valid = out.psi_valid = true;
  out.d_m = projection.d;
  out.psi_rad = uamc_assessment::wrap_angle(yaw - projection.psi);
  out.status = uamc_interfaces::msg::RouteProgress::LOCALISED;
  out.reason = "simulator truth";
  return out;
}

class RouteTruthSamples
{
public:
  explicit RouteTruthSamples(std::shared_ptr<const uamc_course::ArcLengthPath> route)
  : route_(std::move(route))
  {
    if (!route_) {throw std::invalid_argument("route truth requires a planned route");}
  }

  std::optional<uamc_interfaces::msg::RouteProgress> update(
    const builtin_interfaces::msg::Time & stamp, double x, double y, double yaw)
  {
    const int64_t ns = int64_t{stamp.sec} * 1'000'000'000 + stamp.nanosec;
    if (stamp.nanosec >= 1'000'000'000 || ns <= last_ns_ ||
      !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {return std::nullopt;}
    track_route_truth(*route_, x, y, position_);
    last_ns_ = ns;
    return route_truth_message(*route_, *position_, stamp, yaw);
  }

private:
  std::shared_ptr<const uamc_course::ArcLengthPath> route_;
  std::optional<uamc_course::Projection> position_;
  int64_t last_ns_ = 0;
};

}  // namespace uamc_sim
