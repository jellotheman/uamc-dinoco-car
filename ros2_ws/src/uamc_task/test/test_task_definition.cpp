#include "gtest/gtest.h"
#include "uamc_task/task_definition.hpp"

namespace
{
using namespace uamc::task;

TEST(TaskDefinition, RouteCapabilityRequirementsAreExplicitAndOrdered)
{
  using C = Capability;
  EXPECT_EQ(find_task("obstacle_stop")->capabilities, (std::vector<C>{}));
  EXPECT_EQ(find_task("basic_heat")->capabilities, (std::vector<C>{}));
  EXPECT_EQ(find_task("signal_junction")->capabilities,
    (std::vector<C>{C::CameraFrames, C::RouteLandmarks, C::SignalState, C::ConflictOccupancy}));
  EXPECT_EQ(find_task("roundabout")->capabilities,
    (std::vector<C>{C::CameraFrames, C::RouteLandmarks, C::ConflictOccupancy}));
  EXPECT_EQ(find_task("parking")->capabilities,
    (std::vector<C>{C::CameraFrames, C::RouteLandmarks, C::BayOccupancy}));
  EXPECT_EQ(find_task("intermediate")->capabilities,
    (std::vector<C>{C::CameraFrames, C::RouteLandmarks, C::SignalState,
      C::ConflictOccupancy, C::BayOccupancy}));
}

TEST(TaskDefinition, QualificationSteersFromTheLaneAndGatesOnNoTaskState)
{
  const auto * task = find_task("obstacle_stop");
  ASSERT_NE(task, nullptr);
  EXPECT_TRUE(task->has_reference_source(Source::LaneTracker));
  EXPECT_TRUE(task->state_sources.empty());
  EXPECT_FALSE(task->course_marks);
  EXPECT_EQ(task->finish.kind, FinishKind::ObstacleBand);
  EXPECT_FALSE(task->reverse_allowed);
}

TEST(TaskDefinition, BasicJoinsItsTaskStateToTheCameraAndTheScan)
{
  const auto * task = find_task("basic_heat");
  ASSERT_NE(task, nullptr);
  EXPECT_TRUE(task->has_reference_source(Source::LaneTracker));
  EXPECT_EQ(task->state_sources, (std::vector<Source>{Source::Camera, Source::Scan}));
  EXPECT_TRUE(task->course_marks);
  EXPECT_EQ(task->finish.kind, FinishKind::MarkerBand);
  EXPECT_FALSE(task->reverse_allowed);
}

TEST(TaskDefinition, RoundaboutTaskIsSimulationOnlyAndStartsBeforeTheRingEntry)
{
  const auto * task = find_task("roundabout");
  ASSERT_NE(task, nullptr);
  EXPECT_FALSE(task->physical);
  EXPECT_EQ(task->start_id, "start_ring_318");
  EXPECT_EQ(task->handlers, (std::vector<std::string>{"roundabout", "route_finish"}));
  EXPECT_EQ(task->finish.kind, FinishKind::RouteEnd);
  EXPECT_EQ(task->reference_sources,
    (std::vector<Source>{Source::CourseReference, Source::LaneTracker}));
  EXPECT_EQ(task->state_sources, (std::vector<Source>{Source::CourseReference}));
}

TEST(TaskDefinition, OnlyTasksThatParkMayReverseAndTheyAreSimulationOnly)
{
  const auto * task = find_task("parking");
  ASSERT_NE(task, nullptr);
  EXPECT_FALSE(task->physical);
  EXPECT_TRUE(task->reverse_allowed);
  EXPECT_EQ(task->start_id, "start_bays");
  EXPECT_EQ(task->handlers, (std::vector<std::string>{handler_kind::Parking}));
  EXPECT_EQ(task->finish.kind, FinishKind::BayPose);
  // The provisional bay-pose criteria (one owner: the handler and the scorer both read these).
  EXPECT_DOUBLE_EQ(task->finish.bay_min_clearance_m, 0.01);
  EXPECT_NEAR(task->finish.bay_max_heading_rad, 8.0 * 3.14159265358979323846 / 180.0, 1e-12);
  EXPECT_EQ(task->reference_sources, (std::vector<Source>{Source::CourseReference}));
  EXPECT_EQ(task->state_sources, (std::vector<Source>{Source::CourseReference}));
  for (const auto & other : task_definitions()) {
    EXPECT_EQ(other.reverse_allowed, other.has_handler(handler_kind::Parking)) << other.id;
  }
}

TEST(TaskDefinition, TheIntermediateRunYieldsAtCrosswalksPassesTheSignalAndRingAndFinishesParked)
{
  // T12: one run on the connected Intermediate route. The handlers bind to the route's features and
  // run in route order; the run ends in the bay, on the parking task's provisional criteria.
  const auto * task = find_task("intermediate");
  ASSERT_NE(task, nullptr);
  EXPECT_FALSE(task->physical);
  EXPECT_EQ(task->start_id, "start_route");
  EXPECT_EQ(task->handlers, (std::vector<std::string>{handler_kind::Crosswalk, handler_kind::Signal,
    handler_kind::Roundabout, handler_kind::Bypass, handler_kind::Parking}));
  EXPECT_EQ(task->finish.kind, FinishKind::BayPose);
  EXPECT_DOUBLE_EQ(task->finish.bay_min_clearance_m, find_task("parking")->finish.bay_min_clearance_m);
  EXPECT_DOUBLE_EQ(task->finish.bay_max_heading_rad, find_task("parking")->finish.bay_max_heading_rad);
  EXPECT_TRUE(task->reverse_allowed);
  EXPECT_FALSE(task->course_marks);
  EXPECT_EQ(task->reference_sources,
    (std::vector<Source>{Source::CourseReference, Source::LaneTracker}));
  EXPECT_EQ(task->state_sources, (std::vector<Source>{Source::CourseReference}));
}

TEST(TaskDefinition, JunctionTaskIsSimulationOnlyAndNamesItsRouteStart)
{
  const auto * task = find_task("signal_junction");
  ASSERT_NE(task, nullptr);
  EXPECT_FALSE(task->physical);
  EXPECT_EQ(task->start_id, "start_route");
  EXPECT_TRUE(task->has_handler("signal"));
  EXPECT_EQ(task->reference_sources,
    (std::vector<Source>{Source::CourseReference, Source::LaneTracker}));
  EXPECT_EQ(task->state_sources, (std::vector<Source>{Source::CourseReference}));
}

TEST(Source, NamesRoundTripAndUnknownNamesAreRefused)
{
  for (const auto source : {Source::LaneTracker, Source::CourseReference, Source::Camera, Source::Scan}) {
    EXPECT_EQ(parse_source(to_string(source)), source);
  }
  EXPECT_STREQ(to_string(Source::LaneTracker), "lane_tracker");
  EXPECT_FALSE(parse_source("lane"));
  EXPECT_FALSE(parse_source(""));
}

TEST(TaskDefinition, FinishBandsKeepTheOriginalDefaultsAndAreInclusive)
{
  const auto & qualification = find_task("obstacle_stop")->finish;
  EXPECT_DOUBLE_EQ(qualification.near_m, 0.12);
  EXPECT_DOUBLE_EQ(qualification.far_m, 0.32);
  EXPECT_TRUE(qualification.contains(0.12));
  EXPECT_TRUE(qualification.contains(0.32));
  EXPECT_FALSE(qualification.contains(0.119));
  const auto & basic = find_task("basic_heat")->finish;
  EXPECT_DOUBLE_EQ(basic.near_m, 0.44);
  EXPECT_DOUBLE_EQ(basic.far_m, 0.62);
  EXPECT_TRUE(basic.contains(0.5));
  EXPECT_FALSE(basic.contains(0.63));
}

TEST(TaskDefinition, UnknownTaskAndSourceAreRefused)
{
  EXPECT_EQ(find_task("valet"), nullptr);
  EXPECT_FALSE(find_task("basic_heat")->has_reference_source(Source::Scan));
}

// Motion authority and the stopping assessment both ask the definition whether a request's source
// is declared, so a task that steers from another source is data, not a code path.
TEST(TaskDefinition, ASourceIsSteeringOnlyWhenTheTaskDeclaresIt)
{
  TaskDefinition task;
  task.reference_sources = {Source::LaneTracker};
  EXPECT_TRUE(task.has_reference_source(Source::LaneTracker));
  EXPECT_FALSE(task.has_reference_source(Source::Scan));
}

TEST(FinishRule, TheBandIsDataAndBothEndsAreInclusive)
{
  FinishRule rule;
  rule.near_m = 1.0;
  rule.far_m = 2.0;
  EXPECT_TRUE(rule.contains(1.0));
  EXPECT_TRUE(rule.contains(2.0));
  EXPECT_FALSE(rule.contains(0.99));
  EXPECT_FALSE(rule.contains(2.01));
}
TEST(TaskDefinition, HandlerListsNameTheRulesEachTaskRuns)
{
  EXPECT_EQ(find_task("obstacle_stop")->handlers,
    (std::vector<std::string>{handler_kind::ObstacleStop}));
  const auto * basic = find_task("basic_heat");
  EXPECT_EQ(basic->handlers, (std::vector<std::string>{
    handler_kind::StopLine, handler_kind::Crosswalk, handler_kind::Bypass,
    handler_kind::FinishMarker}));
  EXPECT_TRUE(basic->has_handler(handler_kind::Bypass));
  EXPECT_FALSE(find_task("obstacle_stop")->has_handler(handler_kind::Bypass));
}

TEST(TaskDefinition, AliasesResolveToTheTaskButNotThroughFindTask)
{
  EXPECT_EQ(find_task_named("qualification"), find_task("obstacle_stop"));
  EXPECT_EQ(find_task_named("basic_heat"), find_task("basic_heat"));
  EXPECT_EQ(find_task("qualification"), nullptr);
  EXPECT_EQ(find_task_named("nope"), nullptr);
}

TEST(TaskDefinition, FlagsReplaceTheTaskNameChecks)
{
  EXPECT_FALSE(find_task("obstacle_stop")->course_marks);
  EXPECT_TRUE(find_task("obstacle_stop")->physical);
  EXPECT_TRUE(find_task("basic_heat")->course_marks);
  EXPECT_FALSE(find_task("basic_heat")->physical);
  EXPECT_EQ(find_task("basic_heat")->practice_title, "Basic Heat practice");
  EXPECT_EQ(find_task("obstacle_stop")->setup_summary, "Autonomous obstacle stop");
}

TEST(TaskDefinition, EveryDefinitionAppearsInTheJsonTheLaunchReads)
{
  const auto json = registry_json();
  for (const auto & task : task_definitions()) {
    EXPECT_NE(json.find("\"id\": \"" + task.id + "\""), std::string::npos) << task.id;
  }
  EXPECT_NE(json.find("\"aliases\": [\"qualification\"]"), std::string::npos);
  EXPECT_NE(json.find("\"course_marks\": true"), std::string::npos);
  // A route task (one that declares a start) says so, with its default start.
  EXPECT_NE(json.find("\"id\": \"roundabout\", \"aliases\": [], \"handlers\": [\"roundabout\", \"route_finish\"], "
      "\"course_marks\": false, \"physical\": false, \"route\": true, \"start_id\": \"start_ring_318\""),
    std::string::npos);
  EXPECT_NE(json.find("\"physical\": true, \"route\": false, \"start_id\": \"\""), std::string::npos);
  // The bay-pose criteria reach the launch layer, only for the tasks that finish on a bay.
  EXPECT_NE(json.find("\"bay_pose\": {\"min_clearance_m\": 0.01, \"max_heading_deg\": 8"),
    std::string::npos);
  std::size_t bay_tasks = 0;
  for (auto at = json.find("bay_pose"); at != std::string::npos; at = json.find("bay_pose", at + 1)) {
    ++bay_tasks;
  }
  EXPECT_EQ(bay_tasks, 2U);  // parking and intermediate
}

}  // namespace

namespace
{
using namespace uamc::task;

TEST(TaskDefinition, ExistingPracticeTasksHaveNoRouteStart)
{
  // D12: the start is an overlay start ID on the definition. Qualification and Basic run on
  // fixed scenes, so neither names one; the first course task (T12) will.
  EXPECT_TRUE(find_task("obstacle_stop")->start_id.empty());
  EXPECT_TRUE(find_task("basic_heat")->start_id.empty());
}
}  // namespace
