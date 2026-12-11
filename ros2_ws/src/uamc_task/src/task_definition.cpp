#include "uamc_task/task_definition.hpp"

#include <algorithm>

namespace uamc::task
{
bool TaskDefinition::requires_input(Input input_kind) const
{
  return std::any_of(inputs.begin(), inputs.end(),
    [input_kind](const RequiredInput & required) {return required.input == input_kind;});
}

bool TaskDefinition::has_reference_source(std::string_view name) const
{
  return std::find(reference_sources.begin(), reference_sources.end(), name) !=
         reference_sources.end();
}

const std::vector<TaskDefinition> & task_definitions()
{
  static const std::vector<TaskDefinition> definitions = [] {
      std::vector<TaskDefinition> tasks;

      TaskDefinition qualification;
      qualification.id = "obstacle_stop";
      qualification.title = "Qualification";
      qualification.inputs = {{Input::Scan, Freshness::Sensor}};
      qualification.reference_sources = {"lane_tracker"};
      qualification.finish = {FinishKind::ObstacleBand, "stop_near_m", "stop_far_m", 0.12, 0.32,
        0.35, false};
      tasks.push_back(std::move(qualification));

      TaskDefinition basic;
      basic.id = "basic_heat";
      basic.title = "Basic";
      basic.inputs = {
        {Input::Scan, Freshness::Sensor},
        {Input::CourseFeatures, Freshness::Sensor},
        {Input::TaskState, Freshness::Command}};
      basic.reference_sources = {"lane_tracker"};
      basic.state_sources = {"camera", "scan"};
      basic.finish = {FinishKind::MarkerBand, "basic_finish_marker_distance_min_m",
        "basic_finish_marker_distance_max_m", 0.44, 0.62, 0.35, true};
      tasks.push_back(std::move(basic));
      return tasks;
    }();
  return definitions;
}

const TaskDefinition * find_task(std::string_view id)
{
  const auto & definitions = task_definitions();
  const auto found = std::find_if(definitions.begin(), definitions.end(),
    [id](const TaskDefinition & definition) {return definition.id == id;});
  return found == definitions.end() ? nullptr : &*found;
}
}  // namespace uamc::task
