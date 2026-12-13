#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/route_binding.hpp"
#include "uamc_mission/route_steps.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
const std::string kData = UAMC_COURSE_DATA_DIR;

// A route by overlay start, via nodes and end; `radius` is the reference's minimum radius.
struct Fixture { std::string start; std::vector<std::string> via; std::string to; double radius; };
const Fixture SIGNAL_TWICE{"start_route", {"318", "333", "261"}, "330", 0.25};
const Fixture RING_TWICE{"start_ring_318", {"318", "333", "321"}, "405", 0.25};
// The real route tasks (uamc_bringup/test/data/course_task_setup.json).
const Fixture SIGNAL_JUNCTION{"start_route", {"56"}, "330", 0.411};
const Fixture ROUNDABOUT_405{"start_ring_318", {"318"}, "405", 0.411};
const Fixture ROUNDABOUT_397{"start_ring_318", {"318"}, "397", 0.411};
const Fixture ROUNDABOUT_367{"start_ring_318", {"318"}, "367", 0.411};
const Fixture INTERMEDIATE{"start_route", {"318", "333"}, "227", 0.411};

struct Planned {
  std::shared_ptr<const uamc_course::CourseSnapshot> course;
  std::shared_ptr<const uamc_course::ArcLengthPath> path;
  std::vector<uamc_course::EdgeId> edges;
};
Planned plan(const Fixture & f)
{
  Planned p;
  p.course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"),
    uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml"));
  p.path = uamc_course::plan_route_reference(
    *p.course, f.start, f.via, f.to, uamc_course::ReferenceConfig{f.radius, 0.05}, &p.edges);
  return p;
}
// The message of the std::invalid_argument `call` throws, or "" when it throws none.
template<typename F> std::string refusal(F call)
{
  try {call();} catch (const std::invalid_argument & e) {return e.what();}
  return "";
}

constexpr double kReach = 0.15 + 0.30 + 0.22 + 0.10;  // route margin, front, stop target, rear
namespace kinds = uamc::task::handler_kind;

std::vector<RouteStep> intermediate_sequence(const Planned & p, std::vector<std::string> * zones)
{
  auto signals = signal_routes(*p.course, *p.path, p.edges);
  auto rings = roundabout_routes(*p.course, *p.path, p.edges);
  auto crosswalks = crosswalk_routes(*p.course, *p.path);
  auto stops = stop_line_routes(*p.course, *p.path);
  auto built = feature_steps(signals, rings, crosswalks, stops, crosswalk_spans(*p.course, *p.path), kReach);
  *zones = built.zone_ids;
  return route_sequence({kinds::Crosswalk, kinds::Signal, kinds::Roundabout, kinds::Bypass,
    kinds::Parking, kinds::StopLine}, built.steps);
}

void expect_steps(const std::vector<RouteStep> & got,
  const std::vector<std::tuple<std::string, std::size_t, double>> & want)
{
  ASSERT_EQ(got.size(), want.size());
  for (std::size_t i = 0; i < want.size(); ++i) {
    EXPECT_EQ(got[i].kind, std::get<0>(want[i])) << i;
    EXPECT_EQ(got[i].binding, std::get<1>(want[i])) << i;
    EXPECT_NEAR(got[i].s_m, std::get<2>(want[i]), 0.01) << i;
  }
}

std::vector<std::string> kind_names(const std::vector<RouteStep> & steps)
{
  std::vector<std::string> result;
  for (const auto & step : steps) {result.push_back(step.kind);}
  return result;
}
}  // namespace

TEST(RouteSequence, TheHandlersRunInRouteOrderWithEachCrosswalkBoundToItsOwnCrossing)
{
  const auto sequence = route_sequence({"crosswalk", "signal", "roundabout", "parking"}, {
    {"parking", 0, 20.0}, {"crosswalk", 0, 1.0}, {"signal", 0, 1.4},
    {"crosswalk", 2, 25.0}, {"roundabout", 0, 8.0}, {"crosswalk", 1, 12.0}});
  EXPECT_EQ(kind_names(sequence),
    (std::vector<std::string>{"crosswalk", "signal", "roundabout", "crosswalk", "parking"}));
  // The crosswalk beyond the bay lies after the parking finish: the run never reaches it.
  EXPECT_EQ(sequence[0].binding, 0U);
  EXPECT_EQ(sequence[3].binding, 1U);
}

TEST(RouteSequence, AStepThatHoldsShortOfTheFeatureBeforeItIsLiveWithIt)
{
  // The signal line lies just past a crosswalk, so the signal holds short of that crosswalk (at its
  // near edge, 1.0): the signal must be live before the crosswalk hands on there, or the car would
  // be at the crosswalk before the signal could hold it.
  const auto sequence = route_sequence({"crosswalk", "signal", "roundabout"}, {
    {"crosswalk", 0, 1.0}, {"signal", 0, 1.4, 1.0}, {"roundabout", 0, 8.0}});
  ASSERT_EQ(sequence.size(), 3U);
  EXPECT_FALSE(sequence[0].with_previous);
  EXPECT_TRUE(sequence[1].with_previous);
  EXPECT_FALSE(sequence[2].with_previous);
  // A step whose stop point is its own line, or with nothing before it, starts alone.
  const auto alone = route_sequence({"signal", "route_finish"}, {
    {"crosswalk", 0, 1.0}, {"signal", 0, 1.4, 1.0}, {"route_finish", 0, 6.0}});
  EXPECT_FALSE(alone[0].with_previous);
  EXPECT_FALSE(alone[1].with_previous);
}

TEST(RouteSequence, ARouteEndFinishComesLastAndUnlistedKindsAreLeftOut)
{
  // The signal task does not yield to crosswalks: a crosswalk on its route binds no handler.
  const auto sequence = route_sequence({"signal", "route_finish"}, {
    {"route_finish", 0, 6.0}, {"crosswalk", 0, 1.0}, {"signal", 0, 1.4}});
  EXPECT_EQ(kind_names(sequence), (std::vector<std::string>{"signal", "route_finish"}));
}

TEST(FeatureSteps, TheIntermediateRouteComposesTheSameStepsAsBefore)
{
  std::vector<std::string> zones;
  expect_steps(intermediate_sequence(plan(INTERMEDIATE), &zones), {
    {kinds::Crosswalk, 0, 1.04}, {kinds::Signal, 0, 1.41}, {kinds::Roundabout, 0, 8.22},
    {kinds::StopLine, 0, 17.68}, {kinds::Crosswalk, 1, 20.45}, {kinds::StopLine, 1, 23.13},
    {kinds::Crosswalk, 2, 30.47}});
  EXPECT_EQ(zones, (std::vector<std::string>{"z_rb1_ring", "z_cw_junction_south", "z_cw_east_road",
    "z_cw_bottom_road", "z_junction_north_conflict", "z_bottom_road_conflict"}));
}

TEST(FeatureSteps, ATwoPassRouteHasOneStepPerVisitInRouteOrder)
{
  std::vector<std::string> zones;
  expect_steps(intermediate_sequence(plan(SIGNAL_TWICE), &zones), {
    {kinds::Crosswalk, 0, 1.04}, {kinds::Signal, 0, 1.41}, {kinds::Roundabout, 0, 8.22},
    {kinds::StopLine, 0, 17.68}, {kinds::Crosswalk, 1, 20.65}, {kinds::StopLine, 1, 23.33},
    {kinds::Crosswalk, 2, 25.44}, {kinds::Signal, 1, 25.81}});
  EXPECT_EQ(zones, (std::vector<std::string>{"z_rb1_ring", "z_cw_junction_south", "z_cw_east_road",
    "z_junction_north_conflict", "z_bottom_road_conflict"}));
}
}  // namespace uamc
