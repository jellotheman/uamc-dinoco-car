#include "uamc_mission/route_bypass.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
// A road lane as the sim world draws it, for a zone given by edges only.
constexpr double LANE_WIDTH_M = 0.35;
// A junction's keep-out: an octagon this far round its centre (the box is 0.8 m across).
constexpr double JUNCTION_RADIUS_M = 0.55;
constexpr double PI = 3.14159265358979323846;

bool finite_value(const std::optional<double> & value)
{
  return value && std::isfinite(*value);
}

bool is_bus_only(const uamc_course::Zone & zone)
{
  return std::any_of(zone.rules.begin(), zone.rules.end(), [](const uamc_course::ZoneRule & rule) {
      const auto allowed = rule.params.find("allowed");
      return rule.type == "lane_use" && allowed != rule.params.end() && allowed->second == "bus_only";
    });
}

KeepOutPolygon polygon_of(const uamc_course::Zone & zone)
{
  KeepOutPolygon polygon;
  for (const auto & point : zone.polygon) {
    polygon.push_back({point.x, point.y});
  }
  return polygon;
}
}  // namespace

std::vector<BypassStretch> bypass_stretches(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path)
{
  std::vector<BypassStretch> result;
  for (const auto & zone : course.overlay().zones) {
    if (zone.kind != "bypass_stretch") {continue;}
    const auto & edges = course.zone_edges(zone.id);
    if (edges.empty()) {
      throw std::invalid_argument("Bypass stretch '" + zone.id + "' names no edge");
    }
    // The stretch's edges, in whatever order the zone lists them, must be one run on the route.
    double begin = INFINITY;
    double end = -INFINITY;
    double covered = 0.0;
    for (const auto & span : path.spans()) {
      if (std::find(edges.begin(), edges.end(), span.edge) != edges.end()) {
        begin = std::min(begin, span.s_begin);
        end = std::max(end, span.s_end);
        covered += span.s_end - span.s_begin;
      }
    }
    if (!std::isfinite(begin)) {continue;}
    if (covered < end - begin - 1e-6) {
      throw std::invalid_argument("Bypass stretch '" + zone.id + "' does not follow the route");
    }
    result.push_back({zone.id, begin, end});
  }
  std::sort(result.begin(), result.end(),
    [](const auto & a, const auto & b) {return a.begin_s_m < b.begin_s_m;});
  return result;
}

std::optional<Proposal> lane_obstacle_hold(
  const std::vector<BypassStretch> & stretches, double along_m, std::optional<double> contact_m,
  double hold_distance_m)
{
  if (!contact_m || !std::isfinite(*contact_m) || *contact_m > hold_distance_m ||
    !std::isfinite(along_m))
  {
    return std::nullopt;
  }
  for (const auto & stretch : stretches) {
    if (along_m >= stretch.begin_s_m && along_m <= stretch.end_s_m) {
      return std::nullopt;
    }
  }
  Proposal proposal;
  proposal.handler = "lane_obstacle";
  proposal.kind = HandlerKind::Constraint;
  proposal.phase = "lane_obstacle";
  proposal.hold = HoldDirective::Wait;
  proposal.narrative = {"waiting_obstacle", "Obstacle in the lane outside a bypass stretch"};
  return proposal;
}

void refuse_crossings_in_bypass(
  const std::vector<RouteStep> & steps, const std::vector<BypassStretch> & stretches)
{
  namespace kinds = uamc::task::handler_kind;
  for (const auto & step : steps) {
    if (step.kind != kinds::Signal && step.kind != kinds::Roundabout && step.kind != kinds::Crosswalk &&
      step.kind != kinds::StopLine)
    {
      continue;
    }
    for (const auto & stretch : stretches) {
      const auto inside = [&](double s) {return s >= stretch.begin_s_m && s <= stretch.end_s_m;};
      if (!inside(step.s_m) && !inside(step.hold_s_m.value_or(step.s_m))) {continue;}
      char where[96];
      std::snprintf(where, sizeof(where), " at s %.2f lies inside bypass stretch '", step.s_m);
      char span[64];
      std::snprintf(span, sizeof(span), "' [%.2f, %.2f]", stretch.begin_s_m, stretch.end_s_m);
      throw std::invalid_argument(step.kind + std::string(" step ") + std::to_string(step.binding) + where +
        stretch.zone_id + span);
    }
  }
}

std::vector<KeepOutPolygon> bypass_keep_out(const uamc_course::CourseSnapshot & course)
{
  const auto & overlay = course.overlay();
  std::vector<KeepOutPolygon> result;
  const auto zone_polygon = [&](const std::string & id) {
      const auto zone = std::find_if(overlay.zones.begin(), overlay.zones.end(),
        [&](const auto & candidate) {return candidate.id == id;});
      if (zone != overlay.zones.end() && !zone->polygon.empty()) {
        result.push_back(polygon_of(*zone));
      }
    };
  for (const auto & zone : overlay.zones) {
    if (!is_bus_only(zone)) {continue;}
    if (!zone.polygon.empty()) {result.push_back(polygon_of(zone));}
    for (const auto edge_id : zone.edges) {
      const auto * edge = course.find_edge(edge_id);
      const auto * from = edge ? course.find_node(edge->from) : nullptr;
      const auto * to = edge ? course.find_node(edge->to) : nullptr;
      if (from == nullptr || to == nullptr) {continue;}
      const double length = std::hypot(to->x - from->x, to->y - from->y);
      if (length <= 0.0) {continue;}
      // A lane-wide rectangle along the edge.
      const double ux = (to->x - from->x) / length;
      const double uy = (to->y - from->y) / length;
      const double nx = -uy * LANE_WIDTH_M / 2.0;
      const double ny = ux * LANE_WIDTH_M / 2.0;
      result.push_back({{from->x - nx, from->y - ny}, {to->x - nx, to->y - ny},
          {to->x + nx, to->y + ny}, {from->x + nx, from->y + ny}});
    }
  }
  for (const auto & crosswalk : overlay.crosswalks) {zone_polygon(crosswalk.zone);}
  for (const auto & roundabout : overlay.roundabouts) {zone_polygon(roundabout.ring_zone);}
  for (const auto & junction : course.junctions()) {
    KeepOutPolygon octagon;
    for (int i = 0; i < 8; ++i) {
      const double angle = (2.0 * i + 1.0) * PI / 8.0;
      octagon.push_back({junction.x + JUNCTION_RADIUS_M * std::cos(angle),
          junction.y + JUNCTION_RADIUS_M * std::sin(angle)});
    }
    result.push_back(std::move(octagon));
  }
  return result;
}

const char * RouteBypassHandler::id() const {return uamc::task::handler_kind::Bypass;}

Proposal RouteBypassHandler::drive(
  double speed_mps, const char * phase, const char * activity, const char * reason) const
{
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = phase;
  proposal.speed_cap_mps = speed_mps;
  proposal.narrative = {activity, reason};
  return proposal;
}

Proposal RouteBypassHandler::wait(const char * phase, const char * activity, const char * reason) const
{
  Proposal proposal = drive(0.0, phase, activity, reason);
  proposal.speed_cap_mps.reset();
  proposal.hold = HoldDirective::Wait;
  return proposal;
}

Proposal RouteBypassHandler::fault(const char * reason) const
{
  return Proposal::faulted(id(), kind(), reason);
}

Proposal RouteBypassHandler::propose(const HandlerInput & input, const RouteEvidence & evidence)
{
  awaiting_departure_ = false;
  const bool route_valid = input.route && input.route->localised() && std::isfinite(input.along_track_m);
  const double along = input.along_track_m;
  if (!route_valid) {
    if (phase_ == RouteBypassPhase::Bypass) {
      return fault("Route position lost during the bypass");
    }
    return wait("approach_obstruction", "waiting_route", "Waiting for route position");
  }
  switch (phase_) {
    case RouteBypassPhase::Watch:
      if (along >= stretch_.end_s_m) {
        done_ = true;
        return drive(config_.cruise_mps, "approach_obstruction", "route_continues",
          "No obstruction on the stretch");
      }
      if (along < stretch_.begin_s_m) {
        return drive(config_.cruise_mps, "approach_obstruction", "approach_stretch",
          "Approaching the stretch where an obstruction may be passed");
      }
      if (!evidence.scan_current) {
        return wait("approach_obstruction", "wait_scan", "Waiting for a current range scan on the stretch");
      }
      if (!evidence.obstacle_contact_m || !std::isfinite(*evidence.obstacle_contact_m)) {
        return drive(config_.cruise_mps, "approach_obstruction", "watch_obstruction",
          "No obstruction in the lane ahead");
      }
      if (*evidence.obstacle_contact_m > config_.hold_distance_m) {
        return drive(
          approach_speed(config_.cruise_mps, *evidence.obstacle_contact_m, config_.hold_distance_m),
          "approach_obstruction", "approach_obstruction", "Approaching the observed obstruction before bypass");
      }
      phase_ = RouteBypassPhase::Wait;
      [[fallthrough]];

    case RouteBypassPhase::Wait: {
        const char * phase = "wait_bypass";
        if (evidence.scan_current && !evidence.obstacle_contact_m) {
          // It went away while the car held: back to watching, and the hold engine releases.
          phase_ = RouteBypassPhase::Watch;
          return drive(config_.cruise_mps, "approach_obstruction", "watch_obstruction",
            "The obstruction is gone");
        }
        if (!evidence.scan_current ||
          !bypass_contact_at_departure(evidence.obstacle_contact_m, config_.hold_distance_m))
        {
          return wait(phase, "wait_bypass", "Waiting for the in-path obstruction at the bypass departure");
        }
        if (evidence.bypass_refusal) {
          return wait(phase, "wait_bypass", evidence.bypass_refusal);
        }
        if (!bypass_clear_to_depart(evidence.bypass, evidence.bypass_stamp_ns, input.hold_started_ns,
          evidence.bypass_length_m, evidence.bypass_steering_rad))
        {
          return wait(phase, "wait_bypass", evidence.bypass == uamc_assessment::Coverage::Occupied ?
            "Bypass departure or return is occupied" : "Waiting for observed-clear bypass and return");
        }
        if (along + *evidence.bypass_length_m + config_.length_margin_m > stretch_.end_s_m) {
          return wait(phase, "wait_bypass", "The bypass would leave the straight stretch");
        }
        awaiting_departure_ = true;
        auto proposal = drive(config_.bypass_speed_mps, phase, "wait_bypass",
          "Holding for measured standstill before bypass");
        proposal.owns_path = true;
        proposal.steering_rad = *evidence.bypass_steering_rad;
        return proposal;
      }

    case RouteBypassPhase::Bypass:
      if (along - departure_s_m_ + 1e-9 < bypass_length_m_) {
        if (!finite_value(evidence.bypass_steering_rad)) {
          return fault("Required bypass tracking evidence lost");
        }
        auto proposal = drive(config_.bypass_speed_mps, "bypass", "bypass",
          "Tracking the observed-clear departure and return reference");
        proposal.owns_path = true;
        proposal.steering_rad = *evidence.bypass_steering_rad;
        return proposal;
      }
      phase_ = RouteBypassPhase::Verify;
      [[fallthrough]];

    case RouteBypassPhase::Verify:
      // After the return arc the car keeps tracking the departure's lane line until it is back on it and
      // its heading has settled; if the stretch ends first the return failed and the car holds (a fault).
      if (!evidence.route_aligned) {
        if (along >= stretch_.end_s_m) {
          return fault("Return to the route could not be verified");
        }
        auto proposal = drive(config_.return_speed_mps, "verify_lane_return", "verify_lane_return",
          "Checking the car is back on the route");
        if (finite_value(evidence.bypass_steering_rad)) {
          proposal.owns_path = true;
          proposal.steering_rad = *evidence.bypass_steering_rad;
        }
        return proposal;
      }
      done_ = true;
      return drive(config_.return_speed_mps, "verify_lane_return", "lane_returned",
        "The car is back on the route after the bypass");
  }
  return fault("Invalid bypass phase");
}

Settlement RouteBypassHandler::settle(
  const HandlerInput & input, const RouteEvidence & evidence, const TaskDecision & outcome)
{
  if (!std::exchange(awaiting_departure_, false) || outcome.state != TaskState::Travel) {
    return {};
  }
  bypass_length_m_ = *evidence.bypass_length_m;
  departure_s_m_ = input.along_track_m;
  phase_ = RouteBypassPhase::Bypass;
  return {Narrative{"bypass", "Permitted bypass departure and return observed clear"}, nullptr};
}
bool RouteAlignmentSettle::update(std::int64_t now_ns, double lateral_m, double heading_rad)
{
  if (!(std::abs(lateral_m) <= lateral_m_) || !(std::abs(heading_rad) <= heading_rad_)) {
    within_since_ns_.reset();
    return false;
  }
  if (!within_since_ns_) {
    within_since_ns_ = now_ns;
  }
  return now_ns - *within_since_ns_ >= persistence_ns_;
}
}  // namespace uamc
