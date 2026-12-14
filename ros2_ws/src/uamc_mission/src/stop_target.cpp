#include "uamc_mission/stop_target.hpp"

#include <algorithm>
#include <cmath>

namespace uamc
{
namespace
{
// A line this far behind the car's position is behind it, not at it.
constexpr double BEHIND_TOLERANCE_M = 0.05;
// A crosswalk starting this close to a stop point starts at it (a crosswalk's own line).
constexpr double CROSSWALK_TOLERANCE_M = 1e-6;
}  // namespace

std::optional<double> route_camera_line(
  const RouteEvidence & evidence, const HandlerInput & input, const StopTargetLimits & limits,
  std::int64_t timeout_ns)
{
  if (!limits.route_camera_lines || !evidence.stop_line_m) {return std::nullopt;}
  const auto stamp = evidence.stop_line_stamp_ns;
  if (stamp <= 0 || stamp > input.now_ns || input.now_ns - stamp > timeout_ns) {return std::nullopt;}
  return evidence.stop_line_m;
}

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

std::vector<RouteSpan> crosswalk_spans(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path)
{
  std::vector<RouteSpan> spans;
  for (const auto & crosswalk : course.overlay().crosswalks) {
    for (const double s : path.s_of_edge_offset(crosswalk.edge, crosswalk.offset_m)) {
      spans.push_back({s, s + crosswalk.length_m});
    }
  }
  std::sort(spans.begin(), spans.end(),
    [](const RouteSpan & a, const RouteSpan & b) {return a.near_s_m < b.near_s_m;});
  return spans;
}

ExpectedStop hold_short_of_crosswalks(
  ExpectedStop stop, const std::vector<RouteSpan> & crosswalks, double reach_m)
{
  // Each step moves the stop point back to a crosswalk's near edge, so it ends.
  for (bool moved = true; moved; ) {
    moved = false;
    const double point = stop.hold_s_m();
    for (const auto & span : crosswalks) {
      if (span.near_s_m < point - CROSSWALK_TOLERANCE_M && span.far_s_m > point - reach_m) {
        stop.hold_short_m = stop.route_s_m - span.near_s_m;
        moved = true;
        break;
      }
    }
  }
  return stop;
}

StopTarget decide_stop_target(
  std::optional<double> camera_distance_m, const std::optional<ExpectedStop> & expected,
  const HandlerInput & input, const StopTargetLimits & limits)
{
  const bool camera = camera_distance_m && std::isfinite(*camera_distance_m);
  const bool route_trusted = expected && input.route && input.route->localised();
  // The camera sees the line; the stop point may be a crosswalk's near edge before it.
  const double hold_short_m = expected ? expected->hold_short_m : 0.0;
  if (route_trusted) {
    const double route_distance = expected->route_s_m - input.along_track_m;
    if (camera && std::abs(*camera_distance_m - route_distance) <= limits.camera_agreement_m) {
      return {*camera_distance_m - hold_short_m, StopTargetSource::Camera};
    }
    return {std::max(0.0, route_distance - hold_short_m - limits.route_margin_m),
      StopTargetSource::Route};
  }
  if (camera) {
    return {*camera_distance_m - hold_short_m, StopTargetSource::Camera};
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
