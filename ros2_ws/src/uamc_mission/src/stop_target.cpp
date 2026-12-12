#include "uamc_mission/stop_target.hpp"

#include <algorithm>
#include <cmath>

namespace uamc
{
namespace
{
// A line this far behind the car's position is behind it, not at it.
constexpr double BEHIND_TOLERANCE_M = 0.05;
}  // namespace

std::optional<ExpectedStop> expected_stop_ahead(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::string & line_id, double from_s_m)
{
  const auto & lines = course.overlay().stop_lines;
  const auto line = std::find_if(
    lines.begin(), lines.end(), [&](const auto & candidate) {return candidate.id == line_id;});
  if (line == lines.end()) {
    return std::nullopt;
  }
  const auto rule = uamc_course::parse_stop_rule(line->kind);
  if (!rule) {
    return std::nullopt;
  }
  std::optional<double> best;
  for (const double s : path.s_of_edge_offset(line->edge, line->offset_m)) {
    if (s >= from_s_m - BEHIND_TOLERANCE_M && (!best || s < *best)) {
      best = s;
    }
  }
  if (!best) {
    return std::nullopt;
  }
  return ExpectedStop{*rule, *best};
}

StopTarget decide_stop_target(
  std::optional<double> camera_distance_m, const std::optional<ExpectedStop> & expected,
  const HandlerInput & input, const StopTargetLimits & limits)
{
  const bool camera = camera_distance_m && std::isfinite(*camera_distance_m);
  const bool route_trusted = expected && input.route && input.route->localised();
  if (route_trusted) {
    const double route_distance = expected->route_s_m - input.along_track_m;
    if (camera && std::abs(*camera_distance_m - route_distance) <= limits.camera_agreement_m) {
      return {*camera_distance_m, StopTargetSource::Camera};
    }
    return {std::max(0.0, route_distance) + limits.route_margin_m, StopTargetSource::Route};
  }
  if (camera) {
    return {*camera_distance_m, StopTargetSource::Camera};
  }
  return {};
}

SignCheck check_sign(std::string_view sign_type, uamc_course::StopRule rule)
{
  if (sign_type == "stop") {
    return rule == uamc_course::StopRule::Stop ? SignCheck::Agrees : SignCheck::Mismatch;
  }
  if (sign_type == "yield") {
    return rule == uamc_course::StopRule::Yield ? SignCheck::Agrees : SignCheck::Mismatch;
  }
  return SignCheck::NotARuleSign;
}
}  // namespace uamc
