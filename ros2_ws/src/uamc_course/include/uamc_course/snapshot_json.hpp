#pragma once

#include <string>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"

namespace uamc_course
{

/// The whole snapshot as one JSON document (schema "uamc.course_snapshot/1"),
/// for consumers that are not C++ (the sim world writer). Only this library
/// reads course files; the document is a read-only copy of what the snapshot
/// holds: edges are the final travel direction (after any traffic-side
/// reversal), IDs and offsets as in the overlay. Numbers are written with
/// enough digits to round-trip a double.
std::string snapshot_to_json(const CourseSnapshot & course);

/// A declared route to draw: the overlay start, the nodes visited in order, and the end node.
struct PlannedRoute
{
  std::string start_id;
  std::vector<NodeId> via;
  NodeId to;
};

/// The snapshot document plus a top-level "planned_route" object for a viewer that draws the
/// route: the start, via and to as declared, the planned edge IDs, the length, and the drawn
/// reference path as [x, y, yaw, s] points about every `spacing_m`. It is plan_route_reference's
/// path (planned with `config`, the one every node uses), so the viewer and the localizer share
/// one arc length. Points are written about every `spacing_m`. Throws what that call throws.
std::string snapshot_to_json(
  const CourseSnapshot & course, const PlannedRoute & route, const ReferenceConfig & config,
  double spacing_m = 0.05);

}  // namespace uamc_course
