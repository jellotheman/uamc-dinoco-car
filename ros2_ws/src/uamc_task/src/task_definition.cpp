#include "uamc_task/task_definition.hpp"

#include <algorithm>
#include <cstddef>
#include <iomanip>
#include <sstream>

namespace uamc::task
{
const char * to_string(Source source)
{
  switch (source) {
    case Source::LaneTracker: return "lane_tracker";
    case Source::CourseReference: return "course_reference";
    case Source::Camera: return "camera";
    case Source::Scan: return "scan";
  }
  return "";
}

const char * to_string(Capability capability)
{
  switch (capability) {
    case Capability::CameraFrames: return "camera_frames";
    case Capability::RouteLandmarks: return "route_landmarks";
    case Capability::SignalState: return "signal_state";
    case Capability::ConflictOccupancy: return "conflict_occupancy";
    case Capability::BayOccupancy: return "bay_occupancy";
  }
  return "";
}

std::optional<Source> parse_source(std::string_view name)
{
  for (const auto source : {Source::LaneTracker, Source::CourseReference, Source::Camera, Source::Scan}) {
    if (name == to_string(source)) {return source;}
  }
  return std::nullopt;
}

bool TaskDefinition::has_reference_source(Source source) const
{
  return std::find(reference_sources.begin(), reference_sources.end(), source) !=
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
      qualification.reference_sources = {Source::LaneTracker};
      qualification.handlers = {handler_kind::ObstacleStop};
      qualification.aliases = {"qualification"};
      qualification.practice_title = "Qualification practice";
      qualification.setup_summary = "Autonomous obstacle stop";
      qualification.physical = true;
      qualification.finish = {FinishKind::ObstacleBand, "stop_near_m", "stop_far_m", 0.12, 0.32,
        0.35};
      tasks.push_back(std::move(qualification));

      TaskDefinition basic;
      basic.id = "basic_heat";
      basic.title = "Basic";
      basic.reference_sources = {Source::LaneTracker};
      basic.handlers = {
        handler_kind::StopLine, handler_kind::Crosswalk, handler_kind::Bypass,
        handler_kind::FinishMarker};
      basic.practice_title = "Basic Heat practice";
      basic.setup_summary = "Autonomous Basic Heat";
      basic.course_marks = true;
      basic.state_sources = {Source::Camera, Source::Scan};
      basic.finish = {FinishKind::MarkerBand, "basic_finish_marker_distance_min_m",
        "basic_finish_marker_distance_max_m", 0.44, 0.62, 0.35};
      tasks.push_back(std::move(basic));

      TaskDefinition junction;
      junction.id = "signal_junction";
      junction.title = "Signal junction";
      junction.reference_sources = {Source::CourseReference, Source::LaneTracker};
      junction.state_sources = {Source::CourseReference};
      junction.capabilities = {Capability::CameraFrames, Capability::RouteLandmarks,
        Capability::SignalState, Capability::ConflictOccupancy};
      junction.handlers = {handler_kind::Signal, handler_kind::RouteFinish};
      junction.practice_title = "Signal junction practice";
      junction.setup_summary = "Signalized junction";
      junction.start_id = "start_route";
      junction.finish.kind = FinishKind::RouteEnd;
      tasks.push_back(std::move(junction));

      TaskDefinition roundabout;
      roundabout.id = "roundabout";
      roundabout.title = "Roundabout";
      roundabout.reference_sources = {Source::CourseReference, Source::LaneTracker};
      roundabout.state_sources = {Source::CourseReference};
      roundabout.capabilities = {Capability::CameraFrames, Capability::RouteLandmarks,
        Capability::ConflictOccupancy};
      roundabout.handlers = {handler_kind::Roundabout, handler_kind::RouteFinish};
      roundabout.practice_title = "Roundabout practice";
      roundabout.setup_summary = "Roundabout entry and exit";
      roundabout.start_id = "start_ring_318";
      roundabout.finish.kind = FinishKind::RouteEnd;
      tasks.push_back(std::move(roundabout));

      // Sim-only until the car's reverse is checked (C1).
      TaskDefinition parking;
      parking.id = "parking";
      parking.title = "Parking";
      parking.reference_sources = {Source::CourseReference};
      parking.state_sources = {Source::CourseReference};
      parking.capabilities = {Capability::CameraFrames, Capability::RouteLandmarks,
        Capability::BayOccupancy};
      parking.handlers = {handler_kind::Parking};
      parking.practice_title = "Parking practice";
      parking.setup_summary = "Reverse parking in the assigned bay";
      parking.start_id = "start_bays";
      parking.reverse_allowed = true;
      parking.finish.kind = FinishKind::BayPose;
      tasks.push_back(std::move(parking));

      // T12, sim-only: one Intermediate run on the connected route. Each crosswalk on the route is
      // yielded to, then the signal, the roundabout and the parking bay, in route order (mission
      // binds each kind to its features on the route); it finishes parked, reversing only there.
      TaskDefinition intermediate;
      intermediate.id = "intermediate";
      intermediate.title = "Intermediate";
      intermediate.reference_sources = {Source::CourseReference, Source::LaneTracker};
      intermediate.state_sources = {Source::CourseReference};
      intermediate.capabilities = {Capability::CameraFrames, Capability::RouteLandmarks,
        Capability::SignalState, Capability::ConflictOccupancy, Capability::BayOccupancy};
      intermediate.handlers = {
        handler_kind::Crosswalk, handler_kind::Signal, handler_kind::Roundabout, handler_kind::Bypass,
        handler_kind::Parking};
      intermediate.practice_title = "Intermediate Heat practice";
      intermediate.setup_summary = "Crosswalks, signal, roundabout and parking";
      intermediate.start_id = "start_route";
      intermediate.reverse_allowed = true;
      intermediate.finish.kind = FinishKind::BayPose;
      tasks.push_back(std::move(intermediate));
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
  // The bay-pose criteria are the one place the launch layer's scorer reads them from.
  const auto bay_pose = [](const TaskDefinition & task) {
      if (task.finish.kind != FinishKind::BayPose) {return std::string{};}
      std::ostringstream out;
      out << std::setprecision(9) << ", \"bay_pose\": {\"min_clearance_m\": " <<
        task.finish.bay_min_clearance_m << ", \"max_heading_deg\": " <<
        task.finish.bay_max_heading_rad * 180.0 / 3.14159265358979323846 << "}";
      return out.str();
    };
  // IDs and names are compiled-in identifiers, so no escaping is needed.
  std::string out = "{\n  \"tasks\": [\n";
  const auto & definitions = task_definitions();
  for (std::size_t i = 0; i < definitions.size(); ++i) {
    const auto & task = definitions[i];
    out += "    {\"id\": \"" + task.id + "\", \"aliases\": ";
    append_strings(out, task.aliases);
    out += ", \"handlers\": ";
    append_strings(out, task.handlers);
    out += std::string(", \"course_marks\": ") + (task.course_marks ? "true" : "false") +
      ", \"physical\": " + (task.physical ? "true" : "false") + ", \"route\": " +
      (task.start_id.empty() ? "false" : "true") + ", \"start_id\": \"" + task.start_id + "\"" +
      bay_pose(task);
    out += ", \"capabilities\": [";
    for (std::size_t j = 0; j < task.capabilities.size(); ++j) {
      out += (j ? ", \"" : "\"") + std::string(to_string(task.capabilities[j])) + '"';
    }
    out += "]}";
    out += (i + 1 < definitions.size() ? ",\n" : "\n");
  }
  return out + "  ]\n}\n";
}
}  // namespace uamc::task
