// The course and the route a node plans on it, set up in one place (T8f-a, audit finding 3).
//
// Every node that needs the route (the course matcher, the truth observer, the lane and
// observation nodes through `RouteBinding`, the sim route driver) takes the same seven values:
// the graph and overlay files, the route's start, via nodes and end, and the reference path's
// minimum radius and spacing. They are declared by `declare_route_setup` and built by
// `build_course_route`, so the arc-length parameterisation they share (`route_s`) cannot differ
// between nodes, and the car's measured minimum radius is the one used.
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "uamc_course/graph.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"

namespace uamc_course
{

/// What a launch tells a node about the course and its route (the node parameters
/// `graph_file`, `overlay_file`, `route_start_id`, `route_via`, `route_to`, `route_min_radius_m`,
/// `route_spacing_m`).
struct RouteSetup
{
  std::string graph_file;
  std::string overlay_file;
  std::string start_id;  ///< an overlay start ID
  std::vector<NodeId> via;
  NodeId to;
  ReferenceConfig reference;
};

struct CourseRoute
{
  std::shared_ptr<const CourseSnapshot> course;
  std::vector<EdgeId> edges;  ///< the planned edge IDs
  std::shared_ptr<const ArcLengthPath> path;
};

/// Loads the files, builds the snapshot and plans the route. Throws std::runtime_error (the
/// loaders', the builder's or the planner's refusal).
CourseRoute build_course_route(const RouteSetup & setup);

/// Declares the route parameters on a node (anything with rclcpp's `declare_parameter`; a
/// template so this library stays free of ROS) and returns them. Empty `graph_file` and
/// `overlay_file` mean "no course" (a Basic session) and give no setup; with a course,
/// `route_min_radius_m` has NO default and the node fails at startup without it
/// (rclcpp::exceptions::ParameterUninitializedException). `route_spacing_m` defaults to the
/// resample spacing of `ReferenceConfig`.
template<typename NodeT>
std::optional<RouteSetup> declare_route_setup(NodeT & node)
{
  RouteSetup setup;
  setup.graph_file = node.template declare_parameter<std::string>("graph_file", "");
  setup.overlay_file = node.template declare_parameter<std::string>("overlay_file", "");
  setup.start_id = node.template declare_parameter<std::string>("route_start_id", "");
  setup.via = node.template declare_parameter<std::vector<std::string>>(
    "route_via", std::vector<std::string>{});
  setup.to = node.template declare_parameter<std::string>("route_to", "");
  if (setup.graph_file.empty() || setup.overlay_file.empty()) {
    return std::nullopt;
  }
  setup.reference.min_radius_m = node.template declare_parameter<double>("route_min_radius_m");
  setup.reference.spacing_m = node.template declare_parameter<double>(
    "route_spacing_m", ReferenceConfig{}.spacing_m);
  return setup;
}

}  // namespace uamc_course
