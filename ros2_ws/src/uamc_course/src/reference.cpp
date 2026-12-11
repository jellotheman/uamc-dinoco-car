#include "uamc_course/reference.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

#include "uamc_assessment/angle.hpp"
#include "uamc_course/route.hpp"

namespace uamc_course
{
namespace
{
using uamc_assessment::PI;
constexpr double EPS = 1e-9;

struct Segment
{
  EdgeId edge = 0;
  Point2 a;
  Point2 b;
  double length = 0.0;
  double heading = 0.0;
  NodeId node_end;
};

// A corner sits at the end of segment k and joins k to k + 1.
struct Corner
{
  double turn = 0.0;  // signed, (-pi, pi]
  double demand = 0.0;  // tangent length that gives the minimum radius
  double t = 0.0;  // tangent length used
};

// A straight line (kappa 0) or a constant-curvature arc.
struct Primitive
{
  double x0, y0, h0, kappa, length;
  EdgeId edge_first;
  EdgeId edge_second;  // an arc changes edge at its half way point
};

double tan_half(double turn)
{
  const double a = std::fabs(turn) * 0.5;
  return a > PI / 2.0 - 1e-9 ? 1e9 : std::tan(a);
}

std::map<EdgeId, double> speed_hints(const CourseSnapshot & course)
{
  std::map<EdgeId, double> hints;
  const auto add = [&hints](EdgeId edge, double speed) {
      const auto it = hints.find(edge);
      if (it == hints.end() || speed < it->second) {hints[edge] = speed;}
    };
  for (const auto & hint : course.overlay().speed_hints) {
    for (const auto edge : hint.edges) {add(edge, hint.speed_mps);}
  }
  // A zone may carry a `speed_limit` rule with a `speed_mps` parameter.
  for (const auto & zone : course.overlay().zones) {
    for (const auto & rule : zone.rules) {
      if (rule.type != "speed_limit") {continue;}
      const auto it = rule.params.find("speed_mps");
      if (it == rule.params.end()) {continue;}
      try {
        const double speed = std::stod(it->second);
        for (const auto edge : zone.edges) {add(edge, speed);}
      } catch (const std::exception &) {
        // A malformed parameter gives no hint; the snapshot does not judge it.
      }
    }
  }
  return hints;
}

ReferencePoint evaluate(const Primitive & p, double u)
{
  ReferencePoint pt;
  if (std::fabs(p.kappa) < 1e-12) {
    pt.x = p.x0 + u * std::cos(p.h0);
    pt.y = p.y0 + u * std::sin(p.h0);
    pt.yaw = p.h0;
  } else {
    pt.yaw = p.h0 + p.kappa * u;
    pt.x = p.x0 + (std::sin(pt.yaw) - std::sin(p.h0)) / p.kappa;
    pt.y = p.y0 - (std::cos(pt.yaw) - std::cos(p.h0)) / p.kappa;
  }
  pt.curvature = p.kappa;
  pt.edge = (p.edge_first == p.edge_second || u < 0.5 * p.length) ? p.edge_first : p.edge_second;
  return pt;
}

}  // namespace

// ---- ArcLengthPath ---------------------------------------------------------

ArcLengthPath::ArcLengthPath(std::vector<ReferencePoint> points)
: points_(std::move(points))
{
  if (points_.size() < 2) {throw std::invalid_argument("ArcLengthPath needs at least two points");}
  for (std::size_t i = 1; i < points_.size(); ++i) {
    if (!(points_[i].s > points_[i - 1].s)) {
      throw std::invalid_argument("ArcLengthPath: s must be strictly increasing");
    }
  }
  for (std::size_t i = 0; i < points_.size(); ++i) {
    const double s_end = i + 1 < points_.size() ? points_[i + 1].s : points_[i].s;
    if (spans_.empty() || spans_.back().edge != points_[i].edge) {
      spans_.push_back({points_[i].edge, points_[i].s, s_end});
    } else {
      spans_.back().s_end = s_end;
    }
  }
}

std::size_t ArcLengthPath::index_before(double s) const
{
  const auto it = std::upper_bound(
    points_.begin(), points_.end(), s,
    [](double value, const ReferencePoint & p) {return value < p.s;});
  if (it == points_.begin()) {return 0;}
  return std::min<std::size_t>(it - points_.begin() - 1, points_.size() - 2);
}

ReferencePoint ArcLengthPath::at(double s) const
{
  s = std::clamp(s, 0.0, length());
  const std::size_t i = index_before(s);
  const auto & p0 = points_[i];
  const auto & p1 = points_[i + 1];
  const double f = (s - p0.s) / (p1.s - p0.s);
  ReferencePoint out = p0;
  out.x = p0.x + f * (p1.x - p0.x);
  out.y = p0.y + f * (p1.y - p0.y);
  out.yaw = uamc_assessment::wrap_angle(p0.yaw + f * uamc_assessment::wrap_angle(p1.yaw - p0.yaw));
  out.curvature = p0.curvature + f * (p1.curvature - p0.curvature);
  out.s = s;
  return out;
}

Projection ArcLengthPath::project(double x, double y) const
{
  return project(x, y, 0.0, length());
}

Projection ArcLengthPath::project(double x, double y, double s_min, double s_max) const
{
  s_min = std::max(0.0, s_min);
  s_max = std::min(length(), s_max);
  if (s_max < s_min) {std::swap(s_min, s_max);}
  Projection best;
  double best_dist2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = index_before(s_min); i + 1 < points_.size() && points_[i].s <= s_max; ++i) {
    const auto & p0 = points_[i];
    const auto & p1 = points_[i + 1];
    const double dx = p1.x - p0.x;
    const double dy = p1.y - p0.y;
    const double len2 = dx * dx + dy * dy;
    double f = len2 > 0.0 ? ((x - p0.x) * dx + (y - p0.y) * dy) / len2 : 0.0;
    const double f_lo = std::clamp((s_min - p0.s) / (p1.s - p0.s), 0.0, 1.0);
    const double f_hi = std::clamp((s_max - p0.s) / (p1.s - p0.s), 0.0, 1.0);
    f = std::clamp(f, f_lo, f_hi);
    const double px = p0.x + f * dx;
    const double py = p0.y + f * dy;
    const double dist2 = (x - px) * (x - px) + (y - py) * (y - py);
    if (dist2 < best_dist2 - 1e-15) {
      best_dist2 = dist2;
      best.index = i;
      best.s = p0.s + f * (p1.s - p0.s);
      best.psi = uamc_assessment::wrap_angle(p0.yaw + f * uamc_assessment::wrap_angle(p1.yaw - p0.yaw));
      best.d = -std::sin(best.psi) * (x - px) + std::cos(best.psi) * (y - py);
      best.distance = std::sqrt(dist2);
    }
  }
  return best;
}

std::vector<double> ArcLengthPath::s_of_edge_offset(EdgeId edge, double offset_m) const
{
  std::vector<double> passes;
  for (const auto & span : spans_) {
    if (span.edge == edge) {
      passes.push_back(std::clamp(span.s_begin + offset_m, span.s_begin, span.s_end));
    }
  }
  return passes;
}

double nearest_pass(const std::vector<double> & passes, double s)
{
  return *std::min_element(passes.begin(), passes.end(), [s](double a, double b) {
        return std::fabs(a - s) < std::fabs(b - s);
      });
}

std::optional<std::pair<EdgeId, double>> ArcLengthPath::edge_offset_of_s(double s) const
{
  s = std::clamp(s, 0.0, length());
  for (const auto & span : spans_) {
    if (s <= span.s_end + EPS) {return std::make_pair(span.edge, std::max(0.0, s - span.s_begin));}
  }
  return std::nullopt;
}

// ---- builder ---------------------------------------------------------------

std::vector<std::pair<EdgeId, EdgeId>> all_movements(const CourseSnapshot & course)
{
  std::vector<std::pair<EdgeId, EdgeId>> result;
  for (const auto & in : course.edges()) {
    const auto node = course.node_index(in.to);
    if (!node) {continue;}
    for (const auto out_index : course.out_edges(*node)) {
      result.emplace_back(in.id, course.edges()[out_index].id);
    }
  }
  return result;
}

ReferenceOutcome build_reference(
  const CourseSnapshot & course, const std::vector<EdgeId> & route, const ReferenceConfig & config)
{
  ReferenceOutcome outcome;
  const auto refuse = [&outcome](const char * code, const char * message) {
      ReferenceRefusal r;
      r.code = code;
      r.message = message;
      outcome.refusals.push_back(std::move(r));
      return outcome;
    };
  if (!(config.min_radius_m > 0.0) || !(config.spacing_m > 0.0)) {
    return refuse("reference.bad_config", "min_radius_m and spacing_m must be positive");
  }
  if (route.empty()) {return refuse("reference.empty_route", "the route has no edges");}
  if (!route_is_legal(course, route)) {
    return refuse("reference.route_illegal", "the route is not a legal chain of known edges");
  }

  // Straight segments between the drawn nodes. A zero-length edge adds none.
  std::vector<Segment> segs;
  for (const auto id : route) {
    const Edge * edge = course.find_edge(id);
    const Node * from = course.find_node(edge->from);
    const Node * to = course.find_node(edge->to);
    Segment seg;
    seg.edge = id;
    seg.a = {from->x, from->y};
    seg.b = {to->x, to->y};
    seg.length = std::hypot(seg.b.x - seg.a.x, seg.b.y - seg.a.y);
    seg.node_end = edge->to;
    if (seg.length < EPS) {continue;}
    seg.heading = std::atan2(seg.b.y - seg.a.y, seg.b.x - seg.a.x);
    segs.push_back(seg);
  }
  if (segs.empty()) {
    return refuse("reference.empty_route", "every edge of the route has zero length");
  }

  const std::size_t n = segs.size();
  std::vector<Corner> corners(n - 1);
  for (std::size_t k = 0; k + 1 < n; ++k) {
    corners[k].turn = uamc_assessment::wrap_angle(segs[k + 1].heading - segs[k].heading);
    if (std::fabs(corners[k].turn) > 1e-6) {
      corners[k].demand = config.min_radius_m * tan_half(corners[k].turn);
      corners[k].t = corners[k].demand;
    }
  }
  // The tangent lengths of the two corners on one segment may not overlap.
  // Scaling both by the same factor gives the best possible smaller radius.
  for (int pass = 0; pass < 200; ++pass) {
    bool changed = false;
    for (std::size_t k = 0; k < n; ++k) {
      const double t_start = k > 0 ? corners[k - 1].t : 0.0;
      const double t_end = k < corners.size() ? corners[k].t : 0.0;
      if (t_start + t_end > segs[k].length * (1.0 + 1e-12)) {
        const double f = segs[k].length / (t_start + t_end);
        if (k > 0) {corners[k - 1].t *= f;}
        if (k < corners.size()) {corners[k].t *= f;}
        changed = true;
      }
    }
    if (!changed) {break;}
  }

  double s_drawn = 0.0;
  for (std::size_t k = 0; k < corners.size(); ++k) {
    s_drawn += segs[k].length;
    if (corners[k].demand <= 0.0) {continue;}
    const double radius = corners[k].t / tan_half(corners[k].turn);
    if (radius < config.min_radius_m * (1.0 - 1e-9)) {
      ReferenceRefusal r;
      r.code = "reference.radius_below_minimum";
      r.from_edge = segs[k].edge;
      r.to_edge = segs[k + 1].edge;
      r.node = segs[k].node_end;
      r.s_m = s_drawn;
      r.achieved_radius_m = radius;
      r.required_radius_m = config.min_radius_m;
      r.message = "movement " + std::to_string(r.from_edge) + " -> " + std::to_string(r.to_edge) +
        " at node " + r.node + " (" + std::to_string(r.s_m) + " m along the route): the " +
        std::to_string(std::fabs(corners[k].turn) * 180.0 / PI) +
        " degree turn can be rounded to a radius of " + std::to_string(radius) +
        " m at best; the minimum is " + std::to_string(config.min_radius_m) + " m";
      outcome.refusals.push_back(std::move(r));
    }
  }
  if (!outcome.refusals.empty()) {return outcome;}

  // Feasible. Make each corner as gentle as the neighbours allow, up to
  // rounding at the edge midpoints. Corners only grow, so the radius never
  // drops below the minimum; each step respects the current neighbours.
  for (std::size_t k = 0; k < corners.size(); ++k) {
    if (corners[k].demand <= 0.0) {continue;}
    const double left_room = segs[k].length - (k > 0 ? corners[k - 1].t : 0.0);
    const double right_room = segs[k + 1].length - (k + 1 < corners.size() ? corners[k + 1].t : 0.0);
    const double half = 0.5 * std::min(segs[k].length, segs[k + 1].length);
    corners[k].t = std::max(corners[k].t, std::min({half, left_room, right_room}));
  }

  // Primitives: line, arc, line, arc, ..., line.
  std::vector<Primitive> prims;
  for (std::size_t k = 0; k < n; ++k) {
    const double t_start = k > 0 ? corners[k - 1].t : 0.0;
    const double t_end = k < corners.size() ? corners[k].t : 0.0;
    const double h = segs[k].heading;
    const double len = segs[k].length - t_start - t_end;
    if (len > EPS) {
      prims.push_back(
        {segs[k].a.x + t_start * std::cos(h), segs[k].a.y + t_start * std::sin(h), h, 0.0, len,
          segs[k].edge, segs[k].edge});
    }
    if (k < corners.size() && corners[k].t > EPS) {
      const double t = corners[k].t;
      const double radius = t / tan_half(corners[k].turn);
      prims.push_back(
        {segs[k].b.x - t * std::cos(h), segs[k].b.y - t * std::sin(h), h,
          (corners[k].turn > 0 ? 1.0 : -1.0) / radius, radius * std::fabs(corners[k].turn),
          segs[k].edge, segs[k + 1].edge});
    }
  }

  const auto hints = speed_hints(course);
  double total = 0.0;
  for (const auto & p : prims) {total += p.length;}
  std::vector<ReferencePoint> points;
  std::size_t cursor = 0;
  double cursor_start = 0.0;
  const std::size_t steps = static_cast<std::size_t>(std::floor(total / config.spacing_m + 1e-9));
  for (std::size_t i = 0; i <= steps + 1; ++i) {
    double s = static_cast<double>(i) * config.spacing_m;
    if (i == steps + 1) {
      if (total - static_cast<double>(steps) * config.spacing_m < 1e-6) {break;}
      s = total;
    }
    s = std::min(s, total);
    while (cursor + 1 < prims.size() && s > cursor_start + prims[cursor].length + 1e-12) {
      cursor_start += prims[cursor].length;
      ++cursor;
    }
    ReferencePoint pt = evaluate(prims[cursor], std::min(s - cursor_start, prims[cursor].length));
    pt.s = s;
    pt.dotted = course.find_edge(pt.edge)->dotted;
    const auto hint = hints.find(pt.edge);
    if (hint != hints.end()) {pt.speed_hint_mps = hint->second;}
    points.push_back(pt);
  }
  if (points.size() < 2) {
    return refuse("reference.empty_route", "the route is shorter than the point spacing");
  }
  outcome.path.emplace(std::move(points));
  return outcome;
}

std::shared_ptr<const ArcLengthPath> plan_route_reference(
  const CourseSnapshot & course, const std::string & start_id, const std::vector<NodeId> & via,
  const NodeId & to, std::vector<EdgeId> * edges, const ReferenceConfig & config)
{
  const StartPose * start = course.find_start(start_id);
  if (start == nullptr) {
    throw std::runtime_error("route: unknown start '" + start_id + "'");
  }
  RouteRequest request;
  request.from = start->node;
  request.via = via;
  request.to = to;
  for (const auto id : course.active_closed_edges()) {
    request.blocked_edges.insert(id);
  }
  const auto planned = DijkstraRouteProvider().plan(course, request);
  if (!planned.ok()) {
    throw std::runtime_error("route: not planned: " + planned.detail);
  }
  const auto built = build_reference(course, planned.route.edges, config);
  if (!built.ok()) {
    std::string text = "route: reference refused:";
    for (const auto & refusal : built.refusals) {
      text += " [" + refusal.code + " " + refusal.message + "]";
    }
    throw std::runtime_error(text);
  }
  if (edges != nullptr) {
    *edges = planned.route.edges;
  }
  return std::make_shared<const ArcLengthPath>(*built.path);
}

}  // namespace uamc_course
