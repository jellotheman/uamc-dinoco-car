#ifndef UAMC_TASK__TASK_DEFINITION_HPP_
#define UAMC_TASK__TASK_DEFINITION_HPP_

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace uamc::task
{
// The named inputs that task state and drive requests refer to. The strings exist only at the
// ROS boundary (`DriveRequestV2.source`, `TaskState.sources[].name`); everything else holds a
// `Source`. The task that first drives from the course reference (T9 onward) adds it here.
enum class Source
{
  LaneTracker,  // the lane tracker's steering reference (DriveRequestV2.source "lane_tracker")
  CourseReference,  // the planned course reference, bound to route progress
  Camera,       // the course-feature camera observation ("camera")
  Scan          // the LaserScan ("scan")
};

const char * to_string(Source source);
std::optional<Source> parse_source(std::string_view name);

enum class Capability
{
  CameraFrames, RouteLandmarks, SignalState, ConflictOccupancy, BayOccupancy
};

const char * to_string(Capability capability);

// How the run ends. Each kind names the evidence that must lie in [near_m, far_m] while the
// vehicle holds at a measured standstill. T9 to T11 add kinds (bay pose, route end).
enum class FinishKind
{
  ObstacleBand,  // nearest scan separation to an obstacle ahead (Qualification)
  MarkerBand,    // distance to the finish marker ahead (Basic)
  RouteEnd,      // declared route end, with measured standstill
  BayPose        // the car parked in the assigned bay, with measured standstill (T11)
};

struct FinishRule
{
  FinishKind kind{FinishKind::ObstacleBand};
  // Session parameters that may override the defaults; empty means the defaults are fixed.
  std::string near_param;
  std::string far_param;
  double near_m{};
  double far_m{};
  // Largest marker yaw (rad) that still counts as "ahead" for a MarkerBand.
  double max_yaw_rad{0.35};
  // BayPose only: the finish criteria for the car's footprint in the bay, PROVISIONAL until the
  // organiser gives tolerances. This is the one place they are written: the parking handler
  // and the offline parking scorer both read them (the scorer through registry_json()).
  // Smallest distance from any footprint corner to a line of the bay, and the largest heading
  // difference to the bay's.
  double bay_min_clearance_m{0.01};
  double bay_max_heading_rad{0.13962634015954636};  // 8 degrees
  bool contains(double value) const {return value >= near_m && value <= far_m;}
};

// Rule-handler kind IDs a task definition lists. Mission's factory (the only place that knows the
// classes) maps each ID to a handler; the definition only names them.
namespace handler_kind
{
inline constexpr const char * ObstacleStop = "obstacle_stop";  // Qualification stop and finish
inline constexpr const char * StopLine = "stop_line";          // Stop at a stop line, then the intersection right of way
inline constexpr const char * Crosswalk = "crosswalk";         // Crosswalk yield (Basic: camera and scan; route tasks: its zone)
inline constexpr const char * Bypass = "bypass";               // Basic obstruction bypass (maneuver)
inline constexpr const char * FinishMarker = "finish_marker";  // Basic stop at the finish marker
inline constexpr const char * RouteFinish = "route_finish";
inline constexpr const char * Signal = "signal";              // Signalized junction
inline constexpr const char * Roundabout = "roundabout";      // Yield to the ring, then the route's exit
inline constexpr const char * Parking = "parking";            // Check the bay, reverse into it, finish in its pose
}  // namespace handler_kind

struct TaskDefinition
{
  // The action goal's task string, for example "obstacle_stop" or "basic_heat".
  std::string id;
  // Names the task in motion authority's status texts ("Basic course observation missing").
  std::string title;
  // Sources that may steer this task (DriveRequestV2.source); each is one stamped reference in
  // motion authority.
  std::vector<Source> reference_sources;
  // Sources the TaskState must carry and authority joins to its own history of that input.
  // Empty when the task publishes no state authority gates on (Qualification).
  std::vector<Source> state_sources;
  std::vector<Capability> capabilities;
  FinishRule finish;
  // Rule handlers by kind ID, in the order the run activates them. Arbiter ties go to the
  // earlier handler. Handlers with no entry here do not exist for this task. A route task (one
  // with a `start_id`) lists the kinds it handles; mission binds each to its features on the route
  // and runs them in route order, up to the finish.
  std::vector<std::string> handlers;
  // Other names the launch accepts for this task ("qualification" for `obstacle_stop`).
  std::vector<std::string> aliases;
  // Display strings for the operator view.
  std::string practice_title;   // "Qualification practice"
  std::string setup_summary;    // "Autonomous obstacle stop"
  // The task's scene and recording carry the Basic course marks (course features and crossing
  // occupancy), its scene file is the Basic scene, and authority requires current course features.
  bool course_marks{false};
  // The task can run on the car today.
  bool physical{false};
  // Whether the task may ever command reverse. The live TaskState.reverse_allowed must also
  // be set; only the parking task's maneuver does (T11).
  bool reverse_allowed{false};
  // D12: the overlay start (`uamc_course` `starts`, by ID) the car is placed at for this task.
  // The course matcher initialises its route position from it. Empty: the task has no declared
  // route start (Qualification and Basic run on fixed scenes, not on a course).
  std::string start_id;

  bool has_reference_source(Source source) const;
  bool has_handler(std::string_view kind) const;
  // True for the task ID or any alias.
  bool is_named(std::string_view name) const;
};

// The registered tasks, in definition order.
const std::vector<TaskDefinition> & task_definitions();
// Null when the task ID is unknown.
const TaskDefinition * find_task(std::string_view id);
// Looks up by task ID or alias. Null when unknown.
const TaskDefinition * find_task_named(std::string_view name);
// The registry as JSON for the launch layer (Python), written at build time to
// share/uamc_task/tasks.json: the task IDs, aliases, flags and handler lists.
std::string registry_json();
}  // namespace uamc::task

#endif  // UAMC_TASK__TASK_DEFINITION_HPP_
