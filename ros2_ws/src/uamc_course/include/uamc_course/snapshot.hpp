#pragma once

#include <cstddef>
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

  const Node * find_node(const NodeId & id) const;
  const Edge * find_edge(EdgeId id) const;
  const StartPose * find_start(const std::string & id) const;

  /// Index into nodes(); empty if unknown.
  std::optional<std::size_t> node_index(const NodeId & id) const;
  /// Indices into edges() leaving node `node_index`, in file order.
  const std::vector<std::size_t> & out_edges(std::size_t node_index) const;

  /// Edge IDs of every closure with active == true.
  std::vector<EdgeId> active_closed_edges() const;

private:
  CourseSnapshot() = default;

  GraphData graph_;
  Overlay overlay_;
  std::vector<StartPose> starts_;
  std::unordered_map<NodeId, std::size_t> node_index_;
  std::unordered_map<EdgeId, std::size_t> edge_index_;
  std::vector<std::vector<std::size_t>> out_edges_;
};

}  // namespace uamc_course
