#include "uamc_course/snapshot.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <map>
#include <optional>
#include <set>
#include <utility>

#include "uamc_course/error.hpp"

namespace uamc_course
{

const char * to_string(LandmarkKind kind)
{
  switch (kind) {
    case LandmarkKind::StopLine: return "stop_line";
    case LandmarkKind::Crosswalk: return "crosswalk";
    case LandmarkKind::Sign: return "sign";
    case LandmarkKind::ParkingBay: return "parking_bay";
    case LandmarkKind::FinishLine: return "finish_line";
  }
  return "";
}

namespace
{

// A zone rule's `speed_mps`: the whole text must be a positive finite number.
std::optional<double> parse_speed(const std::string & text)
{
  try {
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    if (used == text.size() && std::isfinite(value) && value > 0.0) {return value;}
  } catch (const std::exception &) {
  }
  return std::nullopt;
}

// Even-odd rule.
bool inside(const std::vector<Point2> & polygon, double x, double y)
{
  bool in = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const Point2 & a = polygon[i];
    const Point2 & b = polygon[j];
    if ((a.y > y) != (b.y > y) && x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) {in = !in;}
  }
  return in;
}

// Least-squares circle through the points (Kasa fit): the centre, then the mean distance to it.
RoundaboutGeometry fit_circle(const std::string & id, const std::vector<std::pair<double, double>> & points)
{
  const double n = static_cast<double>(points.size());
  double mx = 0.0;
  double my = 0.0;
  for (const auto & p : points) {
    mx += p.first;
    my += p.second;
  }
  mx /= n;
  my /= n;
  double suu = 0.0, suv = 0.0, svv = 0.0, suuu = 0.0, svvv = 0.0, suvv = 0.0, svuu = 0.0;
  for (const auto & p : points) {
    const double u = p.first - mx;
    const double v = p.second - my;
    suu += u * u;
    suv += u * v;
    svv += v * v;
    suuu += u * u * u;
    svvv += v * v * v;
    suvv += u * v * v;
    svuu += v * u * u;
  }
  RoundaboutGeometry out;
  out.id = id;
  out.x = mx;
  out.y = my;
  const double det = suu * svv - suv * suv;
  if (std::fabs(det) >= 1e-12) {
    const double c1 = 0.5 * (suuu + suvv);
    const double c2 = 0.5 * (svvv + svuu);
    out.x = mx + (c1 * svv - c2 * suv) / det;
    out.y = my + (c2 * suu - c1 * suv) / det;
  }
  for (const auto & p : points) {
    out.radius_m += std::hypot(p.first - out.x, p.second - out.y);
  }
  out.radius_m /= n;
  return out;
}

}  // namespace

std::shared_ptr<const CourseSnapshot> CourseSnapshot::build(GraphData graph, Overlay overlay)
{
  std::vector<Issue> issues;
  auto problem = [&](const std::string & code, const std::string & message) {
      issues.push_back({code, message});
    };

  // The published graph drives on the right. Keep-left reverses every edge
  // once, here. IDs stay put, so the same ID names the same drawn segment.
  if (overlay.traffic_side == TrafficSide::KeepLeft) {
    for (auto & edge : graph.edges) {
      std::swap(edge.from, edge.to);
      edge.reversed = true;
    }
  }

  if (!overlay.graph_sha256.empty() && overlay.graph_sha256 != graph.sha256) {
    problem(
      "overlay.graph_mismatch",
      "overlay pins graph SHA-256 " + overlay.graph_sha256 + " but the graph is " + graph.sha256);
  }

  std::shared_ptr<CourseSnapshot> snapshot(new CourseSnapshot());
  for (std::size_t i = 0; i < graph.nodes.size(); ++i) {
    if (!snapshot->node_index_.emplace(graph.nodes[i].id, i).second) {
      problem("graph.node_duplicate", "node " + graph.nodes[i].id + " appears more than once");
    }
  }
  for (std::size_t i = 0; i < graph.edges.size(); ++i) {
    const Edge & e = graph.edges[i];
    if (e.id < 0 || e.id > kMaxEdgeId) {
      problem("graph.edge_id", "edge id " + std::to_string(e.id) + " is outside 0.." +
        std::to_string(kMaxEdgeId));
    }
    if (!snapshot->edge_index_.emplace(e.id, i).second) {
      problem("graph.edge_duplicate_id", "edge id " + std::to_string(e.id) + " is used twice");
    }
    if (!snapshot->node_index_.count(e.from) || !snapshot->node_index_.count(e.to)) {
      problem("graph.edge_endpoint", "edge " + std::to_string(e.id) + " names an unknown node");
    }
  }
  if (!issues.empty()) {throw CourseError(std::move(issues));}

  snapshot->out_edges_.assign(graph.nodes.size(), {});
  for (std::size_t i = 0; i < graph.edges.size(); ++i) {
    snapshot->out_edges_[snapshot->node_index_.at(graph.edges[i].from)].push_back(i);
  }

  const auto edge_of = [&](EdgeId id) -> const Edge * {
      const auto it = snapshot->edge_index_.find(id);
      return it == snapshot->edge_index_.end() ? nullptr : &graph.edges[it->second];
    };
  auto check_edge = [&](EdgeId id, const std::string & what) {
      if (edge_of(id) == nullptr) {
        problem("overlay.unknown_edge", what + " refers to edge " + std::to_string(id) +
          ", which is not in the graph");
        return false;
      }
      return true;
    };
  auto check_edges = [&](const std::vector<EdgeId> & ids, const std::string & what) {
      for (const EdgeId id : ids) {check_edge(id, what);}
    };
  auto check_offset = [&](EdgeId id, double offset, double extent, const std::string & what) {
      const Edge * edge = edge_of(id);
      if (edge == nullptr) {return;}  // already reported
      if (!std::isfinite(offset) || !std::isfinite(extent) || offset < 0.0 || extent < 0.0 ||
        offset + extent > edge->length_m + 1e-9)
      {
        problem("overlay.offset_range", what + " offset " + std::to_string(offset) + " m (+ " +
          std::to_string(extent) + " m) does not fit edge " + std::to_string(id) + " of length " +
          std::to_string(edge->length_m) + " m");
      }
    };

  std::set<std::string> stop_lines;
  std::set<std::string> zones;
  for (const auto & z : overlay.zones) {zones.insert(z.id);}

  for (const auto & s : overlay.stop_lines) {
    const std::string what = "stop line '" + s.id + "'";
    check_edge(s.edge, what);
    check_offset(s.edge, s.offset_m, 0.0, what);
    if (!s.zone.empty() && !zones.count(s.zone)) {
      problem("overlay.unknown_ref", what + " refers to zone '" + s.zone + "', which is not defined");
    }
    stop_lines.insert(s.id);
  }
  for (const auto & s : overlay.signals) {
    const std::string what = "signal '" + s.id + "'";
    if (!stop_lines.count(s.stop_line)) {
      problem("overlay.unknown_ref", what + " refers to stop line '" + s.stop_line +
        "', which is not defined");
    }
    if (s.movements.empty()) {
      problem("overlay.value", what + " controls no movements");
    }
    for (const auto & m : s.movements) {
      const std::string mwhat = what + " movement '" + m.id + "'";
      const bool a = check_edge(m.from_edge, mwhat);
      const bool b = check_edge(m.to_edge, mwhat);
      if (a && b && edge_of(m.from_edge)->to != edge_of(m.to_edge)->from) {
        problem("overlay.discontinuous_movement", mwhat + ": edge " + std::to_string(m.from_edge) +
          " ends at node " + edge_of(m.from_edge)->to + " but edge " + std::to_string(m.to_edge) +
          " starts at node " + edge_of(m.to_edge)->from);
      }
    }
  }
  for (const auto & c : overlay.crosswalks) {
    const std::string what = "crosswalk '" + c.id + "'";
    check_edge(c.edge, what);
    // Only the near edge must lie on the edge: a painted crosswalk may run on past the edge's end.
    check_offset(c.edge, c.offset_m, 0.0, what);
    if (!(c.length_m > 0.0) || !std::isfinite(c.length_m)) {
      problem("overlay.value", what + " needs a positive length_m");
    }
    if (!c.zone.empty() && !zones.count(c.zone)) {
      problem("overlay.unknown_ref", what + " refers to zone '" + c.zone + "', which is not defined");
    }
  }
  for (const auto & f : overlay.finish_lines) {
    const std::string what = "finish line '" + f.id + "'";
    check_edge(f.edge, what);
    check_offset(f.edge, f.offset_m, 0.0, what);
  }
  // A finish line ends the run: on its own edge it lies beyond every stop line and beyond the far
  // end of every crosswalk (T8f-d).
  for (const auto & f : overlay.finish_lines) {
    for (const auto & s : overlay.stop_lines) {
      if (s.edge == f.edge && s.offset_m >= f.offset_m) {
        problem("overlay.item_order", "finish line '" + f.id + "' must lie after stop line '" +
          s.id + "' on edge " + std::to_string(f.edge));
      }
    }
    for (const auto & c : overlay.crosswalks) {
      if (c.edge == f.edge && c.offset_m + c.length_m >= f.offset_m) {
        problem("overlay.item_order", "finish line '" + f.id + "' must lie after the far end of crosswalk '" +
          c.id + "' on edge " + std::to_string(f.edge));
      }
    }
  }
  for (const auto & s : overlay.signs) {
    const std::string what = "sign '" + s.id + "'";
    check_edge(s.edge, what);
    check_offset(s.edge, s.offset_m, 0.0, what);
  }

  // One rule per approach: the stop line's `kind` is the encoding. A signal, a stop or yield sign
  // and a roundabout entry that speak of the same approach must agree with it (T8f-b).
  std::map<std::string, const StopLine *> line_by_id;
  for (const auto & line : overlay.stop_lines) {line_by_id[line.id] = &line;}
  std::set<std::string> signalled_lines;
  for (const auto & signal : overlay.signals) {
    const auto it = line_by_id.find(signal.stop_line);
    if (it == line_by_id.end()) {continue;}  // reported above as an unknown reference
    signalled_lines.insert(signal.stop_line);
    if (it->second->kind != "signal") {
      problem("overlay.rule_conflict", "signal '" + signal.id + "' controls stop line '" +
        signal.stop_line + "', whose kind is '" + it->second->kind + "', not 'signal'");
    }
  }
  for (const auto & line : overlay.stop_lines) {
    if (line.kind == "signal" && !signalled_lines.count(line.id)) {
      problem("overlay.rule_conflict", "stop line '" + line.id +
        "' has kind 'signal' but no signal controls it");
    }
  }
  for (const auto & sign : overlay.signs) {
    const std::string what = "sign '" + sign.id + "'";
    const bool rule_sign = sign.type == "stop" || sign.type == "yield";
    if (!rule_sign) {
      if (!sign.stop_line.empty()) {
        problem("overlay.rule_conflict", what + " of type '" + sign.type +
          "' names stop line '" + sign.stop_line + "'; only stop and yield signs do");
      }
      continue;
    }
    if (sign.stop_line.empty()) {
      problem("overlay.rule_conflict", what + " is a " + sign.type + " sign and must name its stop_line");
      continue;
    }
    const auto it = line_by_id.find(sign.stop_line);
    if (it == line_by_id.end()) {
      problem("overlay.unknown_ref", what + " refers to stop line '" + sign.stop_line +
        "', which is not defined");
    } else if (it->second->kind != sign.type) {
      problem("overlay.rule_conflict", what + " is a " + sign.type + " sign but stop line '" +
        sign.stop_line + "' says '" + it->second->kind + "'");
    }
  }
  {
    std::set<EdgeId> entries;
    for (const auto & r : overlay.roundabouts) {
      for (const auto & p : r.entries) {entries.insert(p.edge);}
    }
    for (const auto & line : overlay.stop_lines) {
      if (entries.count(line.edge) && line.kind != "yield") {
        problem("overlay.rule_conflict", "stop line '" + line.id + "' is on roundabout entry edge " +
          std::to_string(line.edge) + " and says '" + line.kind + "'; a roundabout entry yields");
      }
    }
  }
  for (const auto & b : overlay.parking_bays) {
    const std::string what = "parking bay '" + b.id + "'";
    check_edge(b.edge, what);
    if (!(b.length_m > 0.0) || !(b.width_m > 0.0) || !std::isfinite(b.x) || !std::isfinite(b.y) ||
      !std::isfinite(b.yaw_rad))
    {
      problem("overlay.value", what + " needs a finite pose and positive length and width");
    }
  }
  for (const auto & r : overlay.roundabouts) {
    const std::string what = "roundabout '" + r.id + "'";
    check_edges(r.ring_edges, what + " ring");
    if (r.ring_edges.empty()) {problem("overlay.value", what + " has no ring edges");}
    if (!r.ring_zone.empty() && !zones.count(r.ring_zone)) {
      problem("overlay.unknown_ref", what + " refers to ring zone '" + r.ring_zone +
        "', which is not defined");
    }
    for (const auto & p : r.entries) {
      check_edge(p.edge, what + " entry '" + p.id + "'");
      if (!p.zone.empty() && !zones.count(p.zone)) {
        problem("overlay.unknown_ref", what + " entry '" + p.id + "' refers to zone '" + p.zone +
          "', which is not defined");
      }
    }
    for (const auto & p : r.exits) {check_edge(p.edge, what + " exit '" + p.id + "'");}
  }
  for (const auto & z : overlay.zones) {
    const std::string what = "zone '" + z.id + "'";
    check_edges(z.edges, what);
    if (z.polygon.empty() && z.edges.empty()) {
      problem("overlay.value", what + " needs a polygon, an edge set, or both");
    }
    if (!z.polygon.empty() && z.polygon.size() < 3) {
      problem("overlay.value", what + " polygon needs at least 3 vertices");
    }
    for (const auto & p : z.polygon) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
        problem("overlay.value", what + " polygon has a non-finite vertex");
        break;
      }
    }
    if (z.rules.empty()) {problem("overlay.value", what + " has no rules");}
    for (const auto & rule : z.rules) {
      if (rule.type.empty()) {
        problem("overlay.value", what + " has a rule with an empty type");
      } else {
        static const std::set<std::string> known_rules{
          "conflict_area", "require_clear", "yield_to_circulating", "yield_to_pedestrians",
          "yield_to_cross_traffic", "lane_use", "pass_static_obstruction", "painted_lane",
          "speed_limit"};
        // Organiser fog rules are unconfirmed; visibility is practice metadata with no runtime effect.
        if (rule.type != "visibility" && known_rules.count(rule.type) == 0) {
          problem("overlay.unknown_rule", what + " has unknown rule type '" + rule.type + "'");
        }
      }
      // A closure has one encoding: `closures`, which the planner reads. A zone rule that says
      // "closed" would be ignored, so it is refused.
      const auto penalty = rule.params.find("penalty");
      if (penalty != rule.params.end() && penalty->second == "closed") {
        problem("overlay.value", what + " rule '" + rule.type + "' says penalty: closed; "
          "a closed road is an entry of `closures` (the planner does not read zone rules)");
      }
      if (rule.type == "speed_limit") {
        const auto speed = rule.params.find("speed_mps");
        if (speed == rule.params.end()) {
          problem("overlay.value", what + " speed_limit rule needs a speed_mps parameter");
        } else if (!parse_speed(speed->second)) {
          problem("overlay.value", what + " speed_limit rule: speed_mps '" + speed->second +
            "' is not a positive finite number");
        }
      }
    }
  }
  for (const auto & c : overlay.closures) {check_edges(c.edges, "closure '" + c.id + "'");}

  std::vector<StartPose> starts;
  for (const auto & s : overlay.starts) {
    const std::string what = "start '" + s.id + "'";
    const auto it = snapshot->node_index_.find(s.node);
    if (it == snapshot->node_index_.end()) {
      problem("overlay.unknown_node", what + " refers to node " + s.node +
        ", which is not in the graph");
      continue;
    }
    const Node & node = graph.nodes[it->second];
    StartPose pose;
    pose.id = s.id;
    pose.node = s.node;
    pose.x = node.x + s.dx_m;
    pose.y = node.y + s.dy_m;
    if (s.yaw_rad) {
      pose.yaw_rad = *s.yaw_rad;
    } else {
      const auto & out = snapshot->out_edges_[it->second];
      if (out.size() != 1) {
        problem("overlay.start_heading", what + ": node " + s.node + " has " +
          std::to_string(out.size()) + " outgoing edges, so give yaw_rad explicitly");
        continue;
      }
      const Node & next = graph.nodes[snapshot->node_index_.at(graph.edges[out[0]].to)];
      pose.yaw_rad = std::atan2(next.y - node.y, next.x - node.x);
    }
    starts.push_back(std::move(pose));
  }

  // Zones cover edges once, here: the listed edges plus, for a polygon, the edges whose midpoint
  // is inside it. A speed limit is then one number per edge (the lowest rule covering it), and a
  // speed_limit zone that covers no edge is an error, never a silently missing limit.
  for (const auto & z : overlay.zones) {
    std::set<EdgeId> covered(z.edges.begin(), z.edges.end());
    if (z.polygon.size() >= 3) {
      for (const auto & edge : graph.edges) {
        const auto from = snapshot->node_index_.find(edge.from);
        const auto to = snapshot->node_index_.find(edge.to);
        if (from == snapshot->node_index_.end() || to == snapshot->node_index_.end()) {continue;}
        const Node & a = graph.nodes[from->second];
        const Node & b = graph.nodes[to->second];
        if (inside(z.polygon, 0.5 * (a.x + b.x), 0.5 * (a.y + b.y))) {covered.insert(edge.id);}
      }
    }
    snapshot->zone_edges_[z.id] = std::vector<EdgeId>(covered.begin(), covered.end());
    for (const auto & rule : z.rules) {
      if (rule.type != "speed_limit") {continue;}
      const auto speed = rule.params.find("speed_mps");
      const auto value = speed == rule.params.end() ? std::nullopt : parse_speed(speed->second);
      if (!value) {continue;}  // already reported
      if (covered.empty()) {
        problem("overlay.value", "zone '" + z.id + "' has a speed_limit rule but covers no edge");
      }
      for (const EdgeId id : covered) {
        const auto it = snapshot->speed_limits_.find(id);
        if (it == snapshot->speed_limits_.end() || *value < it->second) {
          snapshot->speed_limits_[id] = *value;
        }
      }
    }
  }

  if (!issues.empty()) {throw CourseError(std::move(issues));}

  // Geometry derived from the graph and overlay, computed here and nowhere else.
  const auto point_of = [&](const NodeId & id) -> const Node & {
      return graph.nodes[snapshot->node_index_.at(id)];
    };
  const auto on_edge = [&](const std::string & id, LandmarkKind kind, EdgeId edge_id, double offset) {
      const Edge & edge = *edge_of(edge_id);
      const Node & a = point_of(edge.from);
      const Node & b = point_of(edge.to);
      const double length = std::hypot(b.x - a.x, b.y - a.y);
      Landmark landmark;
      landmark.id = id;
      landmark.kind = kind;
      landmark.edge = edge_id;
      landmark.offset_m = offset;
      landmark.yaw_rad = length > 0.0 ? std::atan2(b.y - a.y, b.x - a.x) : 0.0;
      landmark.x = a.x + (length > 0.0 ? (b.x - a.x) / length * offset : 0.0);
      landmark.y = a.y + (length > 0.0 ? (b.y - a.y) / length * offset : 0.0);
      return landmark;
    };
  for (const auto & item : overlay.stop_lines) {
    snapshot->landmarks_.push_back(on_edge(item.id, LandmarkKind::StopLine, item.edge, item.offset_m));
  }
  for (const auto & item : overlay.crosswalks) {
    snapshot->landmarks_.push_back(on_edge(item.id, LandmarkKind::Crosswalk, item.edge, item.offset_m));
  }
  for (const auto & item : overlay.signs) {
    snapshot->landmarks_.push_back(on_edge(item.id, LandmarkKind::Sign, item.edge, item.offset_m));
  }
  for (const auto & item : overlay.parking_bays) {
    Landmark landmark = on_edge(item.id, LandmarkKind::ParkingBay, item.edge, 0.0);
    landmark.offset_m = (item.x - landmark.x) * std::cos(landmark.yaw_rad) +
      (item.y - landmark.y) * std::sin(landmark.yaw_rad);
    landmark.x = item.x;
    landmark.y = item.y;
    landmark.yaw_rad = item.yaw_rad;
    snapshot->landmarks_.push_back(landmark);
  }
  // Last, so the order of the older kinds is unchanged.
  for (const auto & item : overlay.finish_lines) {
    snapshot->landmarks_.push_back(on_edge(item.id, LandmarkKind::FinishLine, item.edge, item.offset_m));
  }

  // A junction is three or more nodes at one place (to a millimetre).
  std::map<std::pair<long, long>, std::vector<NodeId>> places;
  for (const auto & node : graph.nodes) {
    places[{std::lround(node.x * 1000.0), std::lround(node.y * 1000.0)}].push_back(node.id);
  }
  for (const auto & place : places) {
    if (place.second.size() >= 3) {
      snapshot->junctions_.push_back(
        {static_cast<double>(place.first.first) / 1000.0,
          static_cast<double>(place.first.second) / 1000.0, place.second});
    }
  }

  for (const auto & ring : overlay.roundabouts) {
    std::set<NodeId> seen;
    std::vector<std::pair<double, double>> points;
    for (const EdgeId id : ring.ring_edges) {
      const Edge & edge = *edge_of(id);
      for (const NodeId & node : {edge.from, edge.to}) {
        if (seen.insert(node).second) {
          points.emplace_back(point_of(node).x, point_of(node).y);
        }
      }
    }
    snapshot->roundabouts_.push_back(fit_circle(ring.id, points));
  }

  snapshot->graph_ = std::move(graph);
  snapshot->overlay_ = std::move(overlay);
  snapshot->starts_ = std::move(starts);
  return snapshot;
}

const Node * CourseSnapshot::find_node(const NodeId & id) const
{
  const auto index = node_index(id);
  return index ? &graph_.nodes[*index] : nullptr;
}

const Edge * CourseSnapshot::find_edge(EdgeId id) const
{
  const auto it = edge_index_.find(id);
  return it == edge_index_.end() ? nullptr : &graph_.edges[it->second];
}

const StartPose * CourseSnapshot::find_start(const std::string & id) const
{
  for (const auto & start : starts_) {
    if (start.id == id) {return &start;}
  }
  return nullptr;
}

const Landmark * CourseSnapshot::find_landmark(const std::string & id) const
{
  for (const auto & landmark : landmarks_) {
    if (landmark.id == id) {return &landmark;}
  }
  return nullptr;
}

std::optional<std::size_t> CourseSnapshot::node_index(const NodeId & id) const
{
  const auto it = node_index_.find(id);
  if (it == node_index_.end()) {return std::nullopt;}
  return it->second;
}

const std::vector<std::size_t> & CourseSnapshot::out_edges(std::size_t node_index) const
{
  return out_edges_.at(node_index);
}

const std::vector<EdgeId> & CourseSnapshot::zone_edges(const std::string & zone_id) const
{
  static const std::vector<EdgeId> none;
  const auto it = zone_edges_.find(zone_id);
  return it == zone_edges_.end() ? none : it->second;
}

std::vector<EdgeId> CourseSnapshot::active_closed_edges() const
{
  std::vector<EdgeId> closed;
  for (const auto & closure : overlay_.closures) {
    if (!closure.active) {continue;}
    closed.insert(closed.end(), closure.edges.begin(), closure.edges.end());
  }
  return closed;
}

std::vector<EdgeId> CourseSnapshot::bus_only_edges() const
{
  std::set<EdgeId> edges;
  for (const auto & zone : overlay_.zones) {
    const bool bus_only = std::any_of(zone.rules.begin(), zone.rules.end(), [](const ZoneRule & rule) {
        const auto allowed = rule.params.find("allowed");
        return rule.type == "lane_use" && allowed != rule.params.end() && allowed->second == "bus_only";
      });
    if (bus_only) {
      const auto & covered = zone_edges(zone.id);
      edges.insert(covered.begin(), covered.end());
    }
  }
  return {edges.begin(), edges.end()};
}

}  // namespace uamc_course
