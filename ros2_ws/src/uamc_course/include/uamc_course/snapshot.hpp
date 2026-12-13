#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"

namespace uamc_course
{

/// A start from the overlay, resolved to a course-frame pose.
struct StartPose
{
  std::string id;
  NodeId node;
  double x = 0.0;
  double y = 0.0;
  double yaw_rad = 0.0;
};

enum class LandmarkKind { StopLine, Crosswalk, Sign, ParkingBay, FinishLine };

const char * to_string(LandmarkKind kind);

/// Something on the course the car can pass or see, placed on the course frame once, here: a stop
/// line, crosswalk or sign at `offset_m` along `edge` (the lane centre point and the travel
/// direction there), or a parking bay (its own pose; `offset_m` is the bay centre projected onto
/// its edge). Everyone who needs a landmark's position or its place on a route reads this, not
/// the overlay's edge and offset.
struct Landmark
{
  std::string id;
  LandmarkKind kind = LandmarkKind::StopLine;
  EdgeId edge = 0;
  double offset_m = 0.0;
  double x = 0.0;
  double y = 0.0;
  double yaw_rad = 0.0;
};

/// A road junction: three or more graph nodes at one place (to a millimetre). The centre is
/// where the paint stops and the box begins.
struct Junction
{
  double x = 0.0;
  double y = 0.0;
  std::vector<NodeId> nodes;
};

/// A roundabout's ring as a circle: the least-squares circle through its nodes.
struct RoundaboutGeometry
{
  std::string id;
  double x = 0.0;
  double y = 0.0;
  double radius_m = 0.0;
};

/// The one typed, immutable course description every consumer reads. Built
/// once from a graph and an overlay; there are no setters.
///
/// Traffic side: the published TechFest graph drives on the right. If the
/// overlay says keep_left, every edge is reversed here, once: `from` and `to`
/// swap and `reversed` is set. Edge IDs do not change, so an ID keeps naming
/// the same drawn segment, now travelled the other way; overlay authors write
/// IDs and offsets for the final travel direction. Node IDs are untouched.
class CourseSnapshot
{
public:
  /// Validates everything and returns the snapshot. Throws CourseError listing
  /// all problems (duplicate IDs, bad ranges, every unresolved reference).
  static std::shared_ptr<const CourseSnapshot> build(GraphData graph, Overlay overlay);

  const std::string & course_id() const {return overlay_.id;}
  const std::string & revision() const {return overlay_.revision;}
  TrafficSide traffic_side() const {return overlay_.traffic_side;}
  const std::string & graph_sha256() const {return graph_.sha256;}
  const std::string & overlay_sha256() const {return overlay_.sha256;}

  const std::vector<Node> & nodes() const {return graph_.nodes;}
  const std::vector<Edge> & edges() const {return graph_.edges;}
  const Overlay & overlay() const {return overlay_;}
  const std::vector<StartPose> & starts() const {return starts_;}
  /// Every overlay stop line, crosswalk, sign, parking bay and finish line, in that order.
  const std::vector<Landmark> & landmarks() const {return landmarks_;}
  const std::vector<Junction> & junctions() const {return junctions_;}
  /// One circle per overlay roundabout, in overlay order.
  const std::vector<RoundaboutGeometry> & roundabout_geometry() const {return roundabouts_;}

  const Node * find_node(const NodeId & id) const;
  const Edge * find_edge(EdgeId id) const;
  const StartPose * find_start(const std::string & id) const;
  const Landmark * find_landmark(const std::string & id) const;

  /// Index into nodes(); empty if unknown.
  std::optional<std::size_t> node_index(const NodeId & id) const;
  /// Indices into edges() leaving node `node_index`, in file order.
  const std::vector<std::size_t> & out_edges(std::size_t node_index) const;

  /// The edges a zone covers: its `edges` plus, for a polygon, every edge whose midpoint lies
  /// inside it (even-odd rule). Empty for an unknown zone ID. Resolved once, in `build`.
  const std::vector<EdgeId> & zone_edges(const std::string & zone_id) const;

  /// The speed limit (m/s) on each limited edge: the lowest `speed_limit` zone rule covering it.
  /// The one encoding of a speed limit; the reference path carries it as `speed_hint_mps`.
  const std::map<EdgeId, double> & speed_limits() const {return speed_limits_;}

  /// Edge IDs of every closure with active == true.
  std::vector<EdgeId> active_closed_edges() const;

  /// Every edge of a zone with a `lane_use` rule `allowed: bus_only` (the red bus lane), sorted and
  /// without repeats. The car is never to drive on one: the route planner blocks them with the
  /// closures, and the bypass and the scorers read the zones' polygons.
  std::vector<EdgeId> bus_only_edges() const;

private:
  CourseSnapshot() = default;

  GraphData graph_;
  Overlay overlay_;
  std::vector<StartPose> starts_;
  std::vector<Landmark> landmarks_;
  std::vector<Junction> junctions_;
  std::vector<RoundaboutGeometry> roundabouts_;
  std::map<std::string, std::vector<EdgeId>> zone_edges_;
  std::map<EdgeId, double> speed_limits_;
  std::unordered_map<NodeId, std::size_t> node_index_;
  std::unordered_map<EdgeId, std::size_t> edge_index_;
  std::vector<std::vector<std::size_t>> out_edges_;
};

}  // namespace uamc_course
