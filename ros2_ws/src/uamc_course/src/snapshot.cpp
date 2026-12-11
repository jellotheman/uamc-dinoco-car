#include "uamc_course/snapshot.hpp"

#include <cmath>
#include <set>

#include "uamc_course/error.hpp"

namespace uamc_course
{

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
    check_offset(c.edge, c.offset_m, c.length_m, what);
  }
  for (const auto & s : overlay.signs) {
    const std::string what = "sign '" + s.id + "'";
    check_edge(s.edge, what);
    check_offset(s.edge, s.offset_m, 0.0, what);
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
    for (const auto & p : r.entries) {check_edge(p.edge, what + " entry '" + p.id + "'");}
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
      if (rule.type.empty()) {problem("overlay.value", what + " has a rule with an empty type");}
    }
  }
  for (const auto & h : overlay.speed_hints) {
    const std::string what = "speed hint '" + h.id + "'";
    check_edges(h.edges, what);
    if (!(h.speed_mps > 0.0) || !std::isfinite(h.speed_mps)) {
      problem("overlay.value", what + " needs a positive finite speed_mps");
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

  if (!issues.empty()) {throw CourseError(std::move(issues));}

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

std::vector<EdgeId> CourseSnapshot::active_closed_edges() const
{
  std::vector<EdgeId> closed;
  for (const auto & closure : overlay_.closures) {
    if (!closure.active) {continue;}
    closed.insert(closed.end(), closure.edges.begin(), closure.edges.end());
  }
  return closed;
}

}  // namespace uamc_course
