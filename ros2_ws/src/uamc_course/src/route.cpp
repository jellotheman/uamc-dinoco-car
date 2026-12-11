#include "uamc_course/route.hpp"

#include <functional>
#include <limits>
#include <queue>
#include <utility>

namespace uamc_course
{
namespace
{

// One leg of Dijkstra between two node indices. Returns false if unreachable.
bool plan_leg(
  const CourseSnapshot & course, std::size_t from, std::size_t to,
  const std::set<EdgeId> & blocked, std::vector<EdgeId> & edges, double & cost)
{
  const double inf = std::numeric_limits<double>::infinity();
  const std::size_t n = course.nodes().size();
  std::vector<double> best(n, inf);
  std::vector<std::size_t> via_edge(n, 0);
  std::vector<bool> reached(n, false);
  using Entry = std::pair<double, std::size_t>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  best[from] = 0.0;
  queue.push({0.0, from});
  while (!queue.empty()) {
    const auto [dist, node] = queue.top();
    queue.pop();
    if (dist > best[node]) {continue;}
    if (node == to) {break;}
    for (const std::size_t edge_index : course.out_edges(node)) {
      const Edge & edge = course.edges()[edge_index];
      if (blocked.count(edge.id)) {continue;}
      const std::size_t next = *course.node_index(edge.to);
      const double candidate = dist + edge.length_m;
      if (candidate < best[next]) {
        best[next] = candidate;
        via_edge[next] = edge_index;
        reached[next] = true;
        queue.push({candidate, next});
      }
    }
  }
  if (from != to && !reached[to]) {return false;}
  std::vector<EdgeId> reversed;
  for (std::size_t node = to; node != from;) {
    const Edge & edge = course.edges()[via_edge[node]];
    reversed.push_back(edge.id);
    node = *course.node_index(edge.from);
  }
  edges.insert(edges.end(), reversed.rbegin(), reversed.rend());
  cost += best[to];
  return true;
}

}  // namespace

RouteOutcome DijkstraRouteProvider::plan(
  const CourseSnapshot & course, const RouteRequest & request) const
{
  RouteOutcome outcome;
  for (const EdgeId id : request.blocked_edges) {
    if (course.find_edge(id) == nullptr) {
      outcome.status = RouteStatus::UnknownBlockedEdge;
      outcome.detail = "blocked edge " + std::to_string(id) + " is not in the course";
      return outcome;
    }
  }
  std::vector<NodeId> stops{request.from};
  stops.insert(stops.end(), request.via.begin(), request.via.end());
  stops.push_back(request.to);
  std::vector<std::size_t> indices;
  for (const auto & id : stops) {
    const auto index = course.node_index(id);
    if (!index) {
      outcome.status = RouteStatus::UnknownNode;
      outcome.detail = "node " + id + " is not in the course";
      return outcome;
    }
    indices.push_back(*index);
  }
  for (std::size_t i = 0; i + 1 < indices.size(); ++i) {
    if (!plan_leg(course, indices[i], indices[i + 1], request.blocked_edges,
        outcome.route.edges, outcome.route.cost_m))
    {
      outcome.route = Route{};
      outcome.status = RouteStatus::NoRoute;
      outcome.detail = "no directed route from node " + stops[i] + " to node " + stops[i + 1];
      return outcome;
    }
  }
  outcome.status = RouteStatus::Ok;
  return outcome;
}

bool route_is_legal(
  const CourseSnapshot & course, const std::vector<EdgeId> & edges, const std::set<EdgeId> & blocked)
{
  const Edge * previous = nullptr;
  for (const EdgeId id : edges) {
    const Edge * edge = course.find_edge(id);
    if (edge == nullptr || blocked.count(id)) {return false;}
    if (previous != nullptr && previous->to != edge->from) {return false;}
    previous = edge;
  }
  return true;
}

}  // namespace uamc_course
