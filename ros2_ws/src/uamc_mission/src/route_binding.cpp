#include "uamc_mission/route_binding.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "uamc_assessment/angle.hpp"

namespace uamc
{
namespace
{
// The zone a route feature names, or a refusal: a route task cannot check what it cannot observe.
void require_zone(const uamc_course::CourseSnapshot & course, const std::string & zone_id,
  const std::string & what)
{
  const auto & zones = course.overlay().zones;
  const auto zone = std::find_if(zones.begin(), zones.end(),
    [&](const auto & candidate) {return candidate.id == zone_id;});
  if (zone_id.empty() || zone == zones.end() || zone->polygon.empty()) {
    throw std::invalid_argument(what + " on the route has no zone to observe it in");
  }
}

// "1.41, 25.81": route positions for a refusal message.
std::string format_positions(const std::vector<double> & s)
{
  std::string out;
  for (const double value : s) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.2f", value);
    out += (out.empty() ? "" : ", ") + std::string(buffer);
  }
  return out;
}

const uamc_course::StopLine * find_stop_line(const uamc_course::CourseSnapshot & course, const std::string & id)
{
  for (const auto & line : course.overlay().stop_lines) {if (line.id == id) {return &line;}}
  return nullptr;
}

std::size_t count_pairs(const std::vector<uamc_course::EdgeId> & edges, uamc_course::EdgeId from, uamc_course::EdgeId to)
{
  std::size_t n = 0;
  for (std::size_t i = 0; i + 1 < edges.size(); ++i) {n += edges[i] == from && edges[i + 1] == to;}
  return n;
}
}  // namespace

std::vector<StopLineRoute> stop_line_routes(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path)
{
  std::vector<StopLineRoute> result;
  for (const auto & line : course.overlay().stop_lines) {
    if (uamc_course::parse_stop_rule(line.kind) != uamc_course::StopRule::Stop) {continue;}
    const auto passes = path.s_of_edge_offset(line.edge, line.offset_m);
    if (passes.empty()) {continue;}
    require_zone(course, line.zone, "Stop line '" + line.id + "'");
    for (const double s : passes) {
      result.push_back({{uamc_course::StopRule::Stop, s}, line.id, line.zone});
    }
  }
  std::sort(result.begin(), result.end(), [](const auto & a, const auto & b) {
      return a.line.route_s_m < b.line.route_s_m;
    });
  return result;
}

std::vector<CrosswalkRoute> crosswalk_routes(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path)
{
  std::vector<CrosswalkRoute> result;
  for (const auto & crosswalk : course.overlay().crosswalks) {
    const auto passes = path.s_of_edge_offset(crosswalk.edge, crosswalk.offset_m);
    if (passes.empty()) {continue;}
    require_zone(course, crosswalk.zone, "Crosswalk '" + crosswalk.id + "'");
    for (const double s : passes) {
      result.push_back({{uamc_course::StopRule::Yield, s}, crosswalk.id, crosswalk.zone});
    }
  }
  std::sort(result.begin(), result.end(), [](const auto & a, const auto & b) {
      return a.line.route_s_m < b.line.route_s_m;
    });
  return result;
}

std::optional<SignalRoute> signal_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges)
{
  for (const auto & signal : course.overlay().signals) {
    const auto * stop_line = find_stop_line(course, signal.stop_line);
    if (!stop_line) {continue;}
    const auto line_s = path.s_of_edge_offset(stop_line->edge, stop_line->offset_m);
    std::size_t movements = 0;
    for (const auto & movement : signal.movements) {
      movements += count_pairs(edges, movement.from_edge, movement.to_edge);
    }
    const std::size_t n = std::max(line_s.size(), movements);
    if (n >= 2) {
      throw std::invalid_argument("Route passes signal '" + signal.id + "' " + std::to_string(n) +
        " times (stop line '" + signal.stop_line + "' at s " + format_positions(line_s) +
        "); a route task binds one visit per signal");
    }
  }
  std::optional<SignalRoute> selected;
  for (const auto & signal : course.overlay().signals) {
    const auto line = expected_stop_ahead(course, path, signal.stop_line, 0.0);
    if (!line || line->rule != uamc_course::StopRule::Signal) {continue;}
    for (const auto & movement : signal.movements) {
      const auto pair = std::adjacent_find(edges.begin(), edges.end(), [&](auto from, auto to) {
          return from == movement.from_edge && to == movement.to_edge;
        });
      if (pair == edges.end()) {continue;}
      const uamc_course::Zone * exit = nullptr;
      for (const auto & zone : course.overlay().zones) {
        if (zone.kind != "junction_exit" ||
          std::find(zone.edges.begin(), zone.edges.end(), movement.to_edge) == zone.edges.end())
        {
          continue;
        }
        if (exit) {return std::nullopt;}
        exit = &zone;
      }
      if (!exit || exit->polygon.empty()) {continue;}
      const auto span = std::find_if(path.spans().begin(), path.spans().end(),
        [&](const auto & candidate) {
          return candidate.edge == movement.to_edge && candidate.s_end > line->route_s_m;
        });
      if (span == path.spans().end()) {continue;}
      double clear_s = span->s_begin;
      for (const auto & point : exit->polygon) {
        clear_s = std::max(clear_s, path.project(point.x, point.y, span->s_begin, span->s_end).s);
      }
      if (!selected || line->route_s_m < selected->line.route_s_m) {
        selected = SignalRoute{*line, signal.id, movement.id, exit->id, clear_s};
      }
    }
  }
  return selected;
}

std::optional<RoundaboutRoute> roundabout_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges)
{
  for (const auto & roundabout : course.overlay().roundabouts) {
    std::size_t n = 0;
    std::vector<double> line_s;
    for (const auto & entry : roundabout.entries) {
      n += static_cast<std::size_t>(std::count(edges.begin(), edges.end(), entry.edge));
      for (const auto & line : course.overlay().stop_lines) {
        if (line.edge != entry.edge) {continue;}
        for (const double s : path.s_of_edge_offset(line.edge, line.offset_m)) {line_s.push_back(s);}
      }
    }
    std::sort(line_s.begin(), line_s.end());
    if (n >= 2) {
      throw std::invalid_argument("Route enters roundabout '" + roundabout.id + "' " + std::to_string(n) +
        " times (yield lines at s " + format_positions(line_s) + "); a route task binds one visit per roundabout");
    }
  }
  std::optional<RoundaboutRoute> selected;
  for (const auto & roundabout : course.overlay().roundabouts) {
    if (roundabout.ring_zone.empty()) {continue;}
    for (const auto & entry : roundabout.entries) {
      if (std::find(edges.begin(), edges.end(), entry.edge) == edges.end()) {continue;}
      for (const auto & stop_line : course.overlay().stop_lines) {
        if (stop_line.edge != entry.edge) {continue;}
        const auto line = expected_stop_ahead(course, path, stop_line.id, 0.0);
        if (!line || line->rule != uamc_course::StopRule::Yield) {continue;}
        if (!selected || line->route_s_m < selected->line.route_s_m) {
          selected = RoundaboutRoute{*line, roundabout.id, roundabout.ring_zone};
        }
      }
    }
  }
  return selected;
}

std::optional<ParkingRoute> parking_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::string & bay_id, const ParkingFootprint & footprint, const ParkingTuning & tuning)
{
  const auto & bays = course.overlay().parking_bays;
  const auto found = std::find_if(bays.begin(), bays.end(),
    [&](const auto & candidate) {return candidate.id == bay_id;});
  if (found == bays.end() || found->entry == "forward") {return std::nullopt;}
  const auto projection = path.project(found->x, found->y);
  // The route must run along the bay (the car drives past it and reverses in) and the bay must be
  // on its left (keep-left traffic; the maneuver's first arc turns the car toward it).
  if (std::abs(uamc_assessment::wrap_angle(projection.psi - found->yaw_rad)) > 0.2 ||
    !(projection.d > 0.05))
  {
    return std::nullopt;
  }
  const auto offset = maneuver_start_offset(projection.d, tuning.radius_m, tuning.tail_m);
  if (!offset) {return std::nullopt;}
  ParkingRoute route;
  route.bay_id = bay_id;
  route.bay = {{found->x, found->y, found->yaw_rad}, found->length_m, found->width_m};
  // The route's `s` runs along the bay's parked heading, and the projection is the bay centre's.
  const double parked_u = -(footprint.front_m - footprint.rear_m) / 2.0;
  route.start_s_m = projection.s + parked_u + *offset + tuning.start_margin_m;
  const double near_edge_s = projection.s - found->length_m / 2.0;
  route.inspect_s_m = std::max(0.0, near_edge_s - footprint.front_m - tuning.look_m);
  return route;
}
}  // namespace uamc
