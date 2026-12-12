#include <gtest/gtest.h>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_mission/roundabout_handler.hpp"
#include "uamc_mission/task_runner.hpp"
#include "uamc_mission/yield_handler.hpp"

namespace uamc
{
namespace
{
const std::string kData = UAMC_COURSE_DATA_DIR;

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
  const auto ring = roundabout_route(*course, *path, edges);
  ASSERT_TRUE(ring);
  EXPECT_EQ(ring->roundabout_id, "rb1");
  EXPECT_EQ(ring->ring_zone_id, "z_rb1_ring");
  EXPECT_EQ(ring->line.rule, uamc_course::StopRule::Yield);
  EXPECT_NEAR(ring->line.route_s_m, 1.25, 0.05);
  // A route that never enters the ring has no roundabout.
  std::vector<uamc_course::EdgeId> other;
  const auto signal_path = uamc_course::plan_route_reference(
    *course, "start_route", {"56"}, "330", uamc_course::ReferenceConfig{}, &other);
  EXPECT_FALSE(roundabout_route(*course, *signal_path, other));
}
}  // namespace uamc
