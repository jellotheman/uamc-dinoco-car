#include "uamc_task/task_definition.hpp"

#include <algorithm>
#include <cstddef>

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

bool TaskDefinition::has_handler(std::string_view kind) const
{
  return std::find(handlers.begin(), handlers.end(), kind) != handlers.end();
}

bool TaskDefinition::is_named(std::string_view name) const
{
  return id == name || std::find(aliases.begin(), aliases.end(), name) != aliases.end();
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
      qualification.handlers = {handler_kind::ObstacleStop};
      qualification.aliases = {"qualification"};
      qualification.practice_title = "Qualification practice";
      qualification.setup_summary = "Autonomous obstacle stop";
      qualification.physical = true;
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
      basic.handlers = {
        handler_kind::StopSign, handler_kind::Crosswalk, handler_kind::Bypass,
        handler_kind::FinishMarker};
      basic.practice_title = "Basic Heat practice";
      basic.setup_summary = "Autonomous Basic Heat";
      basic.course_marks = true;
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

const TaskDefinition * find_task_named(std::string_view name)
{
  const auto & definitions = task_definitions();
  const auto found = std::find_if(definitions.begin(), definitions.end(),
    [name](const TaskDefinition & definition) {return definition.is_named(name);});
  return found == definitions.end() ? nullptr : &*found;
}

namespace
{
void append_strings(std::string & out, const std::vector<std::string> & values)
{
  out += '[';
  for (std::size_t i = 0; i < values.size(); ++i) {
    out += (i ? ", \"" : "\"") + values[i] + '"';
  }
  out += ']';
}
}  // namespace

std::string registry_json()
{
  // IDs and names are compiled-in identifiers, so no escaping is needed.
  std::string out = "{\n  \"tasks\": [\n";
  const auto & definitions = task_definitions();
  for (std::size_t i = 0; i < definitions.size(); ++i) {
    const auto & task = definitions[i];
    out += "    {\"id\": \"" + task.id + "\", \"title\": \"" + task.title + "\", \"aliases\": ";
    append_strings(out, task.aliases);
    out += ", \"handlers\": ";
    append_strings(out, task.handlers);
    out += std::string(", \"course_marks\": ") + (task.course_marks ? "true" : "false") +
      ", \"physical\": " + (task.physical ? "true" : "false") + "}" +
      (i + 1 < definitions.size() ? "," : "") + "\n";
  }
  return out + "  ]\n}\n";
}
}  // namespace uamc::task
