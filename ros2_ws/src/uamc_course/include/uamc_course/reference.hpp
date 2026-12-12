#pragma once

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "uamc_course/snapshot.hpp"

namespace uamc_course
{

enum class Motion { Forward, Reverse };

/// One resampled point of a reference path. Everything about "where along the
/// route" is `s`, the cumulative arc length from the first point in metres.
struct ReferencePoint
{
  double x = 0.0;  ///< course frame, metres
  double y = 0.0;
  double yaw = 0.0;  ///< tangent heading, radians (travel direction for Forward)
  double curvature = 0.0;  ///< signed 1/m, positive turns left
  double s = 0.0;
  std::optional<double> speed_hint_mps;  ///< lowest overlay hint covering the source edge
  bool dotted = false;  ///< the source edge's dotted flag (passing allowed)
  Motion motion = Motion::Forward;  ///< Reverse is unused until T11
  EdgeId edge = 0;  ///< the route edge this point was drawn from
};

/// A point's place on a path: arc length, signed lateral offset (positive left
/// of the travel direction) and the path heading there.
struct Projection
{
  double s = 0.0;
  double d = 0.0;
  double psi = 0.0;  ///< path tangent heading at `s`
  double distance = 0.0;  ///< distance to the path (equals |d| away from the ends)
  std::size_t index = 0;  ///< index of the path point at or before `s`
};

struct EdgeSpan
{
  EdgeId edge = 0;
  double s_begin = 0.0;
  double s_end = 0.0;
};

/// THE arc-length parameterisation of a reference path. Immutable. T2 builds
/// it from a route; T5 projects the estimated pose onto it to get the route
/// cursor. Nobody keeps a second copy of `s`.
class ArcLengthPath
{
public:
  /// Needs at least two points with strictly increasing `s`; throws
  /// std::invalid_argument otherwise.
  explicit ArcLengthPath(std::vector<ReferencePoint> points);

  const std::vector<ReferencePoint> & points() const {return points_;}
  double length() const {return points_.back().s;}
  /// One span per run of points drawn from the same route edge, in route order.
  const std::vector<EdgeSpan> & spans() const {return spans_;}

  /// Interpolated pose and curvature at `s` (clamped to 0..length). Attributes
  /// come from the point at or before `s`.
  ReferencePoint at(double s) const;

  /// Nearest point of the path to (x, y).
  Projection project(double x, double y) const;
  /// Same, but only looking at s in [s_min, s_max]. A route can pass the same
  /// spot twice (a loop), so a localizer gives the window around its cursor.
  Projection project(double x, double y, double s_min, double s_max) const;

  /// Route-edge offset <-> path s: the offset is metres from the start of the edge's span. The
  /// smoothed path is slightly shorter than the drawn edges, so offsets near an edge's far end
  /// clamp to the span. A route may drive an edge more than once (a loop), so this is the `s` of
  /// the point on EVERY pass, in route order; empty if the edge is not on the path. This is the
  /// one landmark-to-`s` mapping: a landmark's `s` is `s_of_edge_offset(landmark.edge,
  /// landmark.offset_m)`.
  std::vector<double> s_of_edge_offset(EdgeId edge, double offset_m) const;
  std::optional<std::pair<EdgeId, double>> edge_offset_of_s(double s) const;

private:
  std::size_t index_before(double s) const;

  std::vector<ReferencePoint> points_;
  std::vector<EdgeSpan> spans_;
};

/// The pass (one of a landmark's route positions) nearest to `s`, the car's position on the route;
/// `passes` must not be empty. Anyone who has to say which pass of a repeated edge a landmark is
/// on (the localizer, the truth observer) asks here.
double nearest_pass(const std::vector<double> & passes, double s);

struct ReferenceConfig
{
  /// The car's minimum turning radius (physical_vehicle.yaml `vehicle.min_turn_radius_m`, through
  /// config/reference.yaml). A corner that cannot be rounded to at least this radius is refused.
  /// The value here is a convenience for geometry tests of `build_reference`; every route a node
  /// or tool plans (`plan_route_reference`, `snapshot_to_json`, `build_course_route`) takes the
  /// configured one explicitly, so a launch that forgets it fails instead of using this.
  double min_radius_m = 0.411;
  double spacing_m = 0.05;  ///< resample spacing along the path
};

/// Why a route was not turned into a path. Never a silently infeasible path.
struct ReferenceRefusal
{
  std::string code;  ///< "reference.radius_below_minimum", ".route_illegal", ".empty_route", ".bad_config"
  std::string message;
  /// The movement (two consecutive route edges, joined at `node`). Left at
  /// zero and empty when the refusal is not about a movement.
  EdgeId from_edge = 0;
  EdgeId to_edge = 0;
  NodeId node;
  double s_m = 0.0;  ///< metres along the drawn (unsmoothed) route to the corner
  double achieved_radius_m = 0.0;  ///< best radius the edge lengths allow
  double required_radius_m = 0.0;
};

struct ReferenceOutcome
{
  std::optional<ArcLengthPath> path;  ///< set exactly when `refusals` is empty
  std::vector<ReferenceRefusal> refusals;

  bool ok() const {return path.has_value();}
};

/// Reference path for a planned route (consecutive directed edge IDs of
/// `course`). The drawn nodes are joined by straight edges; every corner is
/// replaced by a circular fillet (line-arc-line, the construction behind
/// Dubins paths): at least the minimum radius, and as gentle as the edge
/// lengths allow (up to rounding at the edge midpoints, the classic corner-
/// cutting limit). The result is tangent-continuous with piecewise-constant
/// curvature, resampled at `spacing_m`. If a corner needs more edge length than
/// exists, the build is refused with the movement and the radius that would be
/// achieved.
ReferenceOutcome build_reference(
  const CourseSnapshot & course, const std::vector<EdgeId> & route,
  const ReferenceConfig & config = {});

/// The route the course declares for a run, planned and drawn: Dijkstra over the directed
/// edges from the node of the overlay start `start_id`, through the `via` nodes in order, to the
/// node `to` (every active closure is blocked), then `build_reference`. Throws
/// std::runtime_error naming the planner's or the builder's refusal. `edges`, if given, receives
/// the planned edge IDs. `config` is required: the same radius and spacing for every node is what
/// keeps one arc-length parameterisation (see `build_course_route`, which every node uses).
std::shared_ptr<const ArcLengthPath> plan_route_reference(
  const CourseSnapshot & course, const std::string & start_id, const std::vector<NodeId> & via,
  const NodeId & to, const ReferenceConfig & config, std::vector<EdgeId> * edges = nullptr);

/// Every movement of the graph: each pair of directed edges where the second
/// leaves the node the first enters (U-turns included).
std::vector<std::pair<EdgeId, EdgeId>> all_movements(const CourseSnapshot & course);

}  // namespace uamc_course
