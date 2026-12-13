#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/route_binding.hpp"
#include "uamc_mission/roundabout_handler.hpp"
#include "uamc_mission/task_runner.hpp"
#include "uamc_mission/yield_handler.hpp"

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
const Fixture VIA_342{"start_route", {"342"}, "405", 0.411};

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

using uamc_assessment::Coverage;
constexpr std::int64_t kNow = 5'000'000'000;

// The roundabout's yield is the shared yield-to-zone rule with the ring zone (T12).
YieldHandler make(std::int64_t timeout_ns = 350'000'000)
{
  return YieldHandler(kRoundaboutYield, {uamc_course::StopRule::Yield, 1.0}, "z_ring", 0.54, 0.16, 0.30,
           timeout_ns);
}

// The rear axle `along` metres on the route; the line is at 1.0 m.
HandlerInput at(double along, std::int64_t now = kNow)
{
  return HandlerInput{now, std::nullopt, RouteCursor{0, 0.0, along, 2}, along};
}

RouteEvidence ring(Coverage state, std::int64_t stamp = kNow)
{
  RouteEvidence evidence;
  evidence.zones["z_ring"] = ZoneEvidence{state, stamp};
  return evidence;
}
}  // namespace

TEST(RoundaboutHandler, AFreshClearRingLetsTheCarEnterWithoutStopping)
{
  auto handler = make();
  const auto proposal = handler.propose(at(0.35), ring(Coverage::Clear));
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  ASSERT_TRUE(proposal.speed_cap_mps);
  EXPECT_DOUBLE_EQ(*proposal.speed_cap_mps, 0.16);
}

TEST(RoundaboutHandler, OccupiedUnknownOrStaleRingHoldsAtTheLine)
{
  EXPECT_EQ(make().propose(at(0.35), ring(Coverage::Occupied)).hold, HoldDirective::Wait);
  EXPECT_EQ(make().propose(at(0.35), ring(Coverage::Unknown)).hold, HoldDirective::Wait);
  // Never observed (stamp 0) and older than the timeout, but not a newer-than-now stamp either.
  EXPECT_EQ(make().propose(at(0.35), ring(Coverage::Clear, 0)).hold, HoldDirective::Wait);
  EXPECT_EQ(make().propose(at(0.35), ring(Coverage::Clear, kNow - 350'000'001)).hold,
    HoldDirective::Wait);
  EXPECT_EQ(make().propose(at(0.35), ring(Coverage::Clear, kNow + 1)).hold, HoldDirective::Wait);
  EXPECT_EQ(make().propose(at(0.35), ring(Coverage::Clear, kNow - 350'000'000)).hold,
    HoldDirective::ReleaseWhenStopped);
}

TEST(RoundaboutHandler, UsesTheConfiguredEvidenceTimeout)
{
  EXPECT_EQ(make(100'000'000).propose(at(0.35), ring(Coverage::Clear, kNow - 150'000'000)).hold,
    HoldDirective::Wait);
}

TEST(RoundaboutHandler, WaitsForALocalisedRoute)
{
  auto handler = make();
  HandlerInput input{kNow, std::nullopt, std::nullopt, 0.35};
  const auto proposal = handler.propose(input, ring(Coverage::Clear));
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  // A startup wait for the route is not the yield at the line.
  EXPECT_STREQ(proposal.narrative.activity, "waiting_route");
}

TEST(RoundaboutHandler, ARingThatFillsBeforeTheLineHoldsAgain)
{
  auto handler = make();
  EXPECT_EQ(handler.propose(at(0.35), ring(Coverage::Clear)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(0.40), ring(Coverage::Occupied)).hold, HoldDirective::Wait);
  EXPECT_FALSE(handler.done());
}

TEST(RoundaboutHandler, FarFromTheLineItOnlyApproaches)
{
  auto handler = make();
  const auto proposal = handler.propose(at(0.0), ring(Coverage::Occupied));
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(proposal.speed_cap_mps);
}

TEST(RoundaboutHandler, PastTheLineItNeverHoldsForTheRingAndHandsOn)
{
  auto handler = make();
  // The front (0.30 m ahead of the rear axle) reaches the line at 0.70 m.
  EXPECT_EQ(handler.propose(at(0.71), ring(Coverage::Occupied)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(handler.done());
  EXPECT_EQ(handler.propose(at(0.9), ring(Coverage::Unknown)).hold,
    HoldDirective::ReleaseWhenStopped);
}

TEST(RoundaboutHandler, EnteringAnEmptyRingNeverStopsTheRunner)
{
  TaskRunner<RouteEvidence> runner("roundabout", {"roundabout"},
    [](std::string_view, double, std::size_t) {return std::make_unique<YieldHandler>(make());},
    0.16, 0.015, 0.45);
  auto now = kNow;
  for (const double along : {0.0, 0.2, 0.4, 0.6, 0.7}) {
    const auto tick = runner.tick(now, RouteCursor{0, 0.0, along, 2}, along,
      ring(Coverage::Clear, now), MeasuredMotion{now, 0.16}, 0.0);
    EXPECT_EQ(tick.outcome.state, TaskState::Travel) << along;
    now += 100'000'000;
  }
}

TEST(RoundaboutRoute, BindsTheEntryYieldLineAndRingZoneFromTheRoute)
{
  auto overlay = uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml");
  const auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"), overlay);
  std::vector<uamc_course::EdgeId> edges;
  const auto path = uamc_course::plan_route_reference(
    *course, "start_ring_318", {"318"}, "405", uamc_course::ReferenceConfig{}, &edges);
  const auto all = roundabout_routes(*course, *path, edges);
  ASSERT_EQ(all.size(), 1U);
  const auto * ring = &all[0];
  EXPECT_EQ(ring->visit, 1);
  EXPECT_EQ(ring->roundabout_id, "rb1");
  EXPECT_EQ(ring->ring_zone_id, "z_rb1_ring");
  EXPECT_EQ(ring->line.rule, uamc_course::StopRule::Yield);
  EXPECT_NEAR(ring->line.route_s_m, 1.25, 0.05);
  // A route that never enters the ring has no roundabout.
  std::vector<uamc_course::EdgeId> other;
  const auto signal_path = uamc_course::plan_route_reference(
    *course, "start_route", {"56"}, "330", uamc_course::ReferenceConfig{}, &other);
  EXPECT_TRUE(roundabout_routes(*course, *signal_path, other).empty());
}

TEST(RoundaboutRoute, TheRealRoundaboutRoutesBindAsBefore)
{
  for (const auto & [f, s] : std::vector<std::pair<Fixture, double>>{
      {ROUNDABOUT_405, 1.27}, {ROUNDABOUT_397, 1.27}, {ROUNDABOUT_367, 1.27}, {INTERMEDIATE, 8.22}}) {
    const auto p = plan(f);
    const auto all = roundabout_routes(*p.course, *p.path, p.edges);
    ASSERT_EQ(all.size(), 1U) << f.to;
    const auto * ring = &all[0];
    EXPECT_EQ(ring->visit, 1);
    EXPECT_EQ(ring->roundabout_id, "rb1");
    EXPECT_EQ(ring->ring_zone_id, "z_rb1_ring");
    EXPECT_NEAR(ring->line.route_s_m, s, 0.01);
  }
}

TEST(RoundaboutRoutes, BindsEachEntryPassOfATwoPassRouteInRouteOrder)
{
  const auto p = plan(RING_TWICE);
  const auto all = roundabout_routes(*p.course, *p.path, p.edges);
  ASSERT_EQ(all.size(), 2U);
  EXPECT_EQ(all[0].visit, 1);
  EXPECT_EQ(all[1].visit, 2);
  EXPECT_NEAR(all[0].line.route_s_m, 1.27, 0.01);
  EXPECT_NEAR(all[1].line.route_s_m, 25.67, 0.01);
  for (const auto & visit : all) {
    EXPECT_EQ(visit.roundabout_id, "rb1");
    EXPECT_EQ(visit.ring_zone_id, "z_rb1_ring");
  }
}

TEST(RoundaboutRoutes, AnEntryWithoutItsOwnZoneIsRefusedWhenAnotherHasOne)
{
  const auto p = plan(VIA_342);
  const auto message = refusal([&] {roundabout_routes(*p.course, *p.path, p.edges);});
  EXPECT_NE(message.find("rb1_entry_342"), std::string::npos) << message;
}
}  // namespace uamc
