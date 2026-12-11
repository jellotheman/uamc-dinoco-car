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
  // Whether the task may ever command reverse. The live TaskState.reverse_allowed must also
  // be set; nothing reverses yet.
  bool reverse_allowed{false};

  bool requires_input(Input input) const;
  bool has_reference_source(std::string_view name) const;
};

// The registered tasks, in definition order.
const std::vector<TaskDefinition> & task_definitions();
// Null when the task ID is unknown.
const TaskDefinition * find_task(std::string_view id);
}  // namespace uamc::task

#endif  // UAMC_TASK__TASK_DEFINITION_HPP_
