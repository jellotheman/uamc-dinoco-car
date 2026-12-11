#ifndef UAMC_TASK__TASK_DEFINITION_HPP_
#define UAMC_TASK__TASK_DEFINITION_HPP_

#include <string>
#include <string_view>
#include <vector>

namespace uamc::task
{
// What a run must be able to observe before motion authority will permit it. Each input is
// checked for freshness with the limit its `Freshness` names.
enum class Input
{
  Scan,          // a current valid LaserScan
  CourseFeatures,  // a current valid CourseFeatures in base_link (Basic marks)
  TaskState      // a current TaskState joined to the mission intent (see `state_sources`)
};

// Which configured limit applies: `sensor_timeout_s` (observations) or `command_timeout_s`
// (mission outputs). The values are session parameters, not part of the definition.
enum class Freshness {Sensor, Command};

struct RequiredInput
{
  Input input;
  Freshness freshness;
};

// How the run ends. Each kind names the evidence that must lie in [near_m, far_m] while the
// vehicle holds at a measured standstill. T9 to T11 add kinds (bay pose, route end).
enum class FinishKind
{
  ObstacleBand,  // nearest scan separation to an obstacle ahead (Qualification)
  MarkerBand     // distance to the finish marker ahead (Basic)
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
  // The task's state must say the finish is being awaited (finish status not NOT_REACHED, hold
  // set) before the finish evidence is examined. False when the task publishes no gating state.
  bool needs_finish_state{false};

  bool contains(double value) const {return value >= near_m && value <= far_m;}
};

// Rule-handler kind IDs a task definition lists. Mission's factory (the only place that knows the
// classes) maps each ID to a handler; the definition only names them.
namespace handler_kind
{
inline constexpr const char * ObstacleStop = "obstacle_stop";  // Qualification stop and finish
inline constexpr const char * StopSign = "stop_sign";          // Basic stop line and intersection
inline constexpr const char * Crosswalk = "crosswalk";         // Basic crosswalk yield
inline constexpr const char * Bypass = "bypass";               // Basic obstruction bypass (maneuver)
inline constexpr const char * FinishMarker = "finish_marker";  // Basic stop at the finish marker
}  // namespace handler_kind

struct TaskDefinition
{
  // The action goal's task string, for example "obstacle_stop" or "basic_heat".
  std::string id;
  std::string title;
  std::vector<RequiredInput> inputs;
  // Reference source names (DriveRequestV2.source) that may steer this task. The first is the
  // lane tracker; each name maps to one stamped source in motion authority.
  std::vector<std::string> reference_sources;
  // Names of the TaskState sources that the state must carry and authority joins to its own
  // history of that input ("camera" for course features, "scan", "lane"). Empty when the task
  // requires no TaskState.
  std::vector<std::string> state_sources;
  FinishRule finish;
  // Rule handlers by kind ID, in the order the run activates them. Arbiter ties go to the
  // earlier handler. Handlers with no entry here do not exist for this task.
  std::vector<std::string> handlers;
  // Other names the launch accepts for this task ("qualification" for `obstacle_stop`).
  std::vector<std::string> aliases;
  // Display strings for the operator view.
  std::string practice_title;   // "Qualification practice"
  std::string setup_summary;    // "Autonomous obstacle stop"
  // The task's scene and recording carry the Basic course marks (course features and crossing
  // occupancy), and its scene file is the Basic scene.
  bool course_marks{false};
  // The task can run on the car today.
  bool physical{false};
  // Whether the task may ever command reverse. The live TaskState.reverse_allowed must also
  // be set; nothing reverses yet.
  bool reverse_allowed{false};

  bool requires_input(Input input) const;
  bool has_reference_source(std::string_view name) const;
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
