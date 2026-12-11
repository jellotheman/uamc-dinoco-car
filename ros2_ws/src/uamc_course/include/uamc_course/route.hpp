#pragma once

#include <set>
#include <string>
#include <vector>

#include "uamc_course/snapshot.hpp"

namespace uamc_course
{

struct RouteRequest
{
  NodeId from;
  NodeId to;
  /// Visited in order between `from` and `to` (for loops or a roundabout exit).
  std::vector<NodeId> via;
  /// Edges the planner must not use (add CourseSnapshot::active_closed_edges()
  /// and any run-time closure).
  std::set<EdgeId> blocked_edges;
};

struct Route
{
  std::vector<EdgeId> edges;  ///< ordered, each ends where the next begins
  double cost_m = 0.0;  ///< sum of edge lengths
};

enum class RouteStatus { Ok, UnknownNode, UnknownBlockedEdge, NoRoute };

struct RouteOutcome
{
  RouteStatus status = RouteStatus::NoRoute;
  Route route;
  std::string detail;  ///< why, when status != Ok

  bool ok() const {return status == RouteStatus::Ok;}
};

/// The seam where nav2_route (Nav2 Route Server) could replace our search. The
/// route is always a sequence of directed edge IDs of the given snapshot.
class RouteProvider
{
public:
  virtual ~RouteProvider() = default;
  virtual RouteOutcome plan(const CourseSnapshot & course, const RouteRequest & request) const = 0;
};

/// Dijkstra over directed edge IDs, cost = edge length in metres. Only edges
/// leaving the current node are followed, so an illegal move cannot be planned.
class DijkstraRouteProvider : public RouteProvider
{
public:
  RouteOutcome plan(const CourseSnapshot & course, const RouteRequest & request) const override;
};

/// True if every ID exists, none is in `blocked`, and each edge begins where
/// the previous one ends.
bool route_is_legal(
  const CourseSnapshot & course, const std::vector<EdgeId> & edges,
  const std::set<EdgeId> & blocked = {});

}  // namespace uamc_course
