#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "uamc_course/graph.hpp"

namespace uamc_course
{

enum class TrafficSide { KeepRight, KeepLeft };

const char * to_string(TrafficSide side);

struct Point2
{
  double x = 0.0;
  double y = 0.0;
};

// Positions along an edge (`offset_m`) are metres from the edge's start in the
// snapshot's travel direction, i.e. after any traffic-side reversal.

/// What a stop line asks of the car. A line's `kind` is the one place the rule of an approach is
/// written; signals, signs and roundabout entries that speak of the same approach must agree with
/// it (`CourseSnapshot::build` refuses a contradiction, error code `overlay.rule_conflict`).
enum class StopRule { Stop, Yield, Signal };

const char * to_string(StopRule rule);
/// "stop", "yield" or "signal"; empty for anything else.
std::optional<StopRule> parse_stop_rule(const std::string & kind);

/// kind: "stop", "yield" or "signal" (see `StopRule`).
struct StopLine
{
  std::string id;
  EdgeId edge = 0;
  double offset_m = 0.0;
  std::string kind;
  /// Optional zone the line's junction or conflict area is observed in (T12 rules): a route task
  /// stops at a `stop` line, then goes when this zone is seen clear, as it yields to a crosswalk
  /// through the crosswalk's `zone`. Empty: no route task binds the line to a conflict area.
  std::string zone;
};

struct SignalMovement
{
  std::string id;
  EdgeId from_edge = 0;
  EdgeId to_edge = 0;  ///< must start where from_edge ends
};

/// A signal controls its movements through one stop line.
struct Signal
{
  std::string id;
  std::string stop_line;
  std::vector<SignalMovement> movements;
};

struct Crosswalk
{
  std::string id;
  EdgeId edge = 0;
  double offset_m = 0.0;  ///< the near edge (in the travel direction); must lie on the edge
  double length_m = 0.0;  ///< extent along the travel direction; may run on past the edge's end
  /// Optional zone the crossing is observed in (T12): a route task yields to the crosswalk through
  /// this zone's occupancy, as a roundabout entry yields through its `ring_zone`. Empty: the
  /// crosswalk is a landmark only (Basic observes its crossing with the camera and the scan).
  std::string zone;
};

/// Where a task ends: a line across the lane at `offset_m` along `edge` (the near edge in the travel
/// direction). The finish of Basic Heat and of the practice courses is this item, nothing else.
struct FinishLine
{
  std::string id;
  EdgeId edge = 0;
  double offset_m = 0.0;
};

struct Sign
{
  std::string id;
  std::string type;  ///< free-form class name, for example "stop", "one_way"
  EdgeId edge = 0;
  double offset_m = 0.0;
  /// A "stop" or "yield" sign names the stop line it announces, whose kind must match the type;
  /// no other sign names one. The sign never decides the rule or the stop position.
  std::string stop_line;
};

/// side: "left" or "right" of the travel direction. entry: "forward",
/// "reverse" or "either" (D7). Pose is the bay centre in the course frame.
struct ParkingBay
{
  std::string id;
  EdgeId edge = 0;
  std::string side;
  double x = 0.0;
  double y = 0.0;
  double yaw_rad = 0.0;
  double length_m = 0.0;
  double width_m = 0.0;
  std::string entry;
};

struct RoundaboutPort
{
  std::string id;
  EdgeId edge = 0;
  std::string zone;  ///< entries only: the zone this entry yields to; empty: the roundabout's ring_zone
};

struct Roundabout
{
  std::string id;
  std::vector<EdgeId> ring_edges;
  std::string ring_zone;  ///< optional zone id used for the yield check
  std::vector<RoundaboutPort> entries;
  std::vector<RoundaboutPort> exits;
};

/// Generic rule attached to a zone: a type name plus string parameters, so new
/// rules (red bus lane, fog, passing permission) need data, not a new struct.
struct ZoneRule
{
  std::string type;  ///< for example "lane_use", "speed_limit" (needs `speed_mps`), "no_passing"
  std::map<std::string, std::string> params;
};

/// A typed zone: polygon (course frame, metres), edge set, or both.
struct Zone
{
  std::string id;
  std::string kind;  ///< for example "roundabout_ring", "bus_lane", "fog"
  std::vector<Point2> polygon;
  std::vector<EdgeId> edges;
  std::vector<ZoneRule> rules;
};

/// Edges the planner must not use while active (Grand Finale surprise rule).
struct Closure
{
  std::string id;
  std::vector<EdgeId> edges;
  bool active = true;
  std::string reason;
};

/// D12: a start is a graph node plus an offset from it (course frame, metres).
/// Heading is explicit, or taken from the node's single outgoing edge.
struct StartSpec
{
  std::string id;
  NodeId node;
  double dx_m = 0.0;
  double dy_m = 0.0;
  std::optional<double> yaw_rad;
};

/// Everything the graph lacks, as written in the YAML. IDs are unique across
/// the whole overlay. References are resolved when the snapshot is built.
struct Overlay
{
  std::string id;  ///< course id
  std::string revision;
  std::string source;  ///< who wrote it, for example "team practice data"
  TrafficSide traffic_side = TrafficSide::KeepRight;
  std::string graph_sha256;  ///< optional pin; must match the graph if given
  std::string sha256;  ///< of the overlay text (empty for a hand-built overlay)

  std::vector<StartSpec> starts;
  std::vector<StopLine> stop_lines;
  std::vector<Signal> signals;
  std::vector<Crosswalk> crosswalks;
  std::vector<FinishLine> finish_lines;
  std::vector<Sign> signs;
  std::vector<ParkingBay> parking_bays;
  std::vector<Roundabout> roundabouts;
  std::vector<Zone> zones;
  std::vector<Closure> closures;
};

/// Parse overlay YAML (yaml-cpp). Structural and duplicate-ID problems are
/// collected and thrown together as a CourseError. Reference checks against
/// the graph happen in CourseSnapshot::build.
Overlay parse_overlay(const std::string & yaml, const std::string & label);

/// Read a file and parse it ("overlay.unreadable" if it cannot be read).
Overlay load_overlay_file(const std::string & path);

}  // namespace uamc_course
