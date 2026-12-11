#include "uamc_mission/reference_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "uamc_assessment/angle.hpp"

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

AdaptedReference ReferenceAdapter::adapt_course(
  const uamc_course::ArcLengthPath & course_path, double s_begin, double length_m,
  const OdomFromCourse & odom_from_course, std::int64_t stamp_ns, std::int64_t now_ns)
{
  if (!std::isfinite(s_begin) || !std::isfinite(length_m) || length_m <= 0.0 ||
    !std::isfinite(odom_from_course.x) || !std::isfinite(odom_from_course.y) ||
    !std::isfinite(odom_from_course.yaw))
  {
    return refuse(TrackFailure::NoReference, "empty or non-finite course window");
  }
  if (now_ns - stamp_ns > max_age_ns_) {
    return refuse(TrackFailure::StaleReference, "course reference too old");
  }
  const double s_end = std::min(s_begin + length_m, course_path.length());
  s_begin = std::max(s_begin, 0.0);
  if (!(s_end > s_begin)) {
    return refuse(TrackFailure::NoReference, "course window is outside the path");
  }

  // Course -> odom, then (body frame only) odom -> body.
  std::optional<OdomFromBody> body;
  if (frame_ == ReferenceFrame::Body) {
    body = lookup_ ? lookup_(stamp_ns) : std::nullopt;
    if (!body || !std::isfinite(body->x) || !std::isfinite(body->y) || !std::isfinite(body->yaw)) {
      return refuse(TrackFailure::PoseUnavailable, "odom to base_link transform unavailable at stamp");
    }
  }
  const auto place = [&](double x, double y, double yaw) {
      const double cc = std::cos(odom_from_course.yaw);
      const double sc = std::sin(odom_from_course.yaw);
      ReferencePose odom{odom_from_course.x + cc * x - sc * y,
        odom_from_course.y + sc * x + cc * y, yaw + odom_from_course.yaw};
      if (!body) {return odom;}
      const double cb = std::cos(body->yaw);
      const double sb = std::sin(body->yaw);
      const double dx = odom.x - body->x;
      const double dy = odom.y - body->y;
      return ReferencePose{cb * dx + sb * dy, -sb * dx + cb * dy, odom.yaw - body->yaw};
    };

  ReferencePath path;
  path.stamp_ns = stamp_ns;
  path.id = next_id_++;
  const auto first = course_path.at(s_begin);
  path.direction =
    first.motion == uamc_course::Motion::Reverse ? Direction::Reverse : Direction::Forward;
  const auto add = [&](const uamc_course::ReferencePoint & p) {
      auto pose = place(p.x, p.y, p.yaw);
      pose.yaw = uamc_assessment::wrap_angle(pose.yaw);
      path.poses.push_back(pose);
    };
  add(first);
  for (const auto & p : course_path.points()) {
    if (p.s <= s_begin) {continue;}
    if (p.s > s_end || p.motion != first.motion) {break;}
    add(p);
  }
  if (path.poses.size() < 2) {
    return refuse(TrackFailure::NoReference, "course window holds fewer than two points");
  }
  return {std::move(path), std::nullopt};
}
}  // namespace uamc
