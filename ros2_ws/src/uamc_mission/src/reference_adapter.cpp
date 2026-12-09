#include "uamc_mission/reference_adapter.hpp"

#include <cmath>
#include <utility>

namespace uamc
{
namespace
{
AdaptedReference refuse(TrackFailure failure, const char * reason)
{
  AdaptedReference result;
  result.failure = CannotTrack{failure, reason};
  return result;
}
}  // namespace

ReferenceAdapter::ReferenceAdapter(
  ReferenceFrame frame, double max_reference_age_s, OdomFromBodyLookup lookup)
: frame_(frame), max_age_ns_(static_cast<std::int64_t>(max_reference_age_s * 1e9)),
  lookup_(std::move(lookup))
{
}

AdaptedReference ReferenceAdapter::adapt(
  const std::vector<BodyPoint> & points, std::int64_t stamp_ns, std::int64_t now_ns)
{
  ReferencePath path;
  path.stamp_ns = stamp_ns;
  path.id = next_id_++;
  path.poses.reserve(points.size() + 1);
  if (frame_ == ReferenceFrame::Body) {
    for (const auto & point : points) {
      path.poses.push_back({point.x, point.y, 0.0});
    }
    return {std::move(path), std::nullopt};
  }

  if (points.empty()) {
    return refuse(TrackFailure::NoReference, "empty lane path");
  }
  for (const auto & point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      return refuse(TrackFailure::NoReference, "non-finite lane path");
    }
  }
  if (now_ns - stamp_ns > max_age_ns_) {
    return refuse(TrackFailure::StaleReference, "lane path too old");
  }
  const auto body = lookup_ ? lookup_(stamp_ns) : std::nullopt;
  if (!body || !std::isfinite(body->x) || !std::isfinite(body->y) || !std::isfinite(body->yaw)) {
    return refuse(TrackFailure::PoseUnavailable, "odom to base_link transform unavailable at image stamp");
  }

  const double c = std::cos(body->yaw);
  const double s = std::sin(body->yaw);
  path.poses.push_back({body->x, body->y, body->yaw});
  for (const auto & point : points) {
    path.poses.push_back({body->x + c * point.x - s * point.y, body->y + s * point.x + c * point.y, 0.0});
  }
  // Each yaw follows the segment to its successor; the last repeats. A
  // zero-length segment keeps the previous yaw.
  double yaw = body->yaw;
  for (std::size_t i = 0; i + 1 < path.poses.size(); ++i) {
    const double dx = path.poses[i + 1].x - path.poses[i].x;
    const double dy = path.poses[i + 1].y - path.poses[i].y;
    if (std::hypot(dx, dy) > 1e-9) {
      yaw = std::atan2(dy, dx);
    }
    path.poses[i].yaw = yaw;
  }
  path.poses.back().yaw = yaw;
  return {std::move(path), std::nullopt};
}
}  // namespace uamc
