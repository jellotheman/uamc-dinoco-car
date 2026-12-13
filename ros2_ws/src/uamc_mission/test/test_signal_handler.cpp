#include <gtest/gtest.h>

#include "uamc_mission/signal_handler.hpp"
#include "uamc_mission/task_runner.hpp"

namespace uamc
{
TEST(SignalHandler, RedAtTheStopLineRequestsAStop)
{
  SignalHandler handler({uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 2.0, 0.10);
  // The rear axle is 0.65 m from the line. With a 0.30 m front footprint and
  // the route-only margin, the signal rule must already ask the car to stop.
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.35, 2}, 0.35};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Red;
  evidence.exit = uamc_assessment::Coverage::Clear;
  const auto proposal = handler.propose(input, evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
}

TEST(SignalHandler, TheRouteMarginIsTheSessionsNumber)
{
  // As above, the rear axle is 0.65 m from the line. With no route margin the stop target is 0.65 m,
  // outside the 0.54 m stop distance, so the signal does not hold yet.
  SignalHandler handler({uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 2.0, 0.10,
    StopTargetLimits{0.30, 0.0});
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.35, 2}, 0.35};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Red;
  evidence.exit = uamc_assessment::Coverage::Clear;
  EXPECT_NE(handler.propose(input, evidence).hold, HoldDirective::Wait);
}

TEST(SignalHandler, GreenWithoutFreshObservationsCannotRelease)
{
  SignalHandler handler({uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 2.0, 0.10);
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.35, 2}, 0.35};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Green;
  evidence.exit = uamc_assessment::Coverage::Clear;
  EXPECT_EQ(handler.propose(input, evidence).hold, HoldDirective::Wait);
}

TEST(SignalHandler, AfterGreenEntryTheCarClearsTheJunctionIfTheLightChanges)
{
  SignalHandler handler({uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 2.0, 0.10);
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.71, 2}, 0.71};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Green;
  evidence.signal_stamp_ns = input.now_ns;
  evidence.exit = uamc_assessment::Coverage::Clear;
  evidence.exit_stamp_ns = input.now_ns;
  ASSERT_EQ(handler.propose(input, evidence).hold, HoldDirective::ReleaseWhenStopped);
  input.now_ns += 10'000'000;
  evidence.signal = SignalAspect::Red;
  evidence.signal_stamp_ns = input.now_ns;
  EXPECT_EQ(handler.propose(input, evidence).hold, HoldDirective::ReleaseWhenStopped);
}
TEST(SignalHandler, AfterEntryLossOfRouteDoesNotStopInsideTheJunction)
{
  SignalHandler handler({uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 2.0, 0.10);
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.71, 2}, 0.71};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Green;
  evidence.signal_stamp_ns = input.now_ns;
  evidence.exit = uamc_assessment::Coverage::Clear;
  evidence.exit_stamp_ns = input.now_ns;
  ASSERT_EQ(handler.propose(input, evidence).hold, HoldDirective::ReleaseWhenStopped);
  input.route.reset();
  evidence.signal = SignalAspect::Red;
  EXPECT_EQ(handler.propose(input, evidence).hold, HoldDirective::ReleaseWhenStopped);
}
// Held short of a crosswalk (review 7.2, S-14; Q-2: commit to entry at the stop point). The line is
// 2.0 m along and the car holds 1.0 m short of it, at the crosswalk's near edge.
TEST(SignalHandler, PermissionLostOnTheCrosswalkDoesNotStopTheCarOnIt)
{
  SignalHandler handler({uamc_course::StopRule::Signal, 2.0, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 3.0, 0.10);
  // Green and a clear exit; the front (rear axle 0.75 m plus 0.30 m) is past the stop point.
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.75, 2}, 0.75};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Green;
  evidence.signal_stamp_ns = input.now_ns;
  evidence.exit = uamc_assessment::Coverage::Clear;
  evidence.exit_stamp_ns = input.now_ns;
  ASSERT_EQ(handler.propose(input, evidence).hold, HoldDirective::ReleaseWhenStopped);
  // The light turns red while the car is on the crosswalk, before the line: it goes on.
  input.now_ns += 30'000'000;
  input.route = RouteCursor{0, 0.0, 0.80, 2};
  input.along_track_m = 0.80;
  evidence.signal = SignalAspect::Red;
  evidence.signal_stamp_ns = input.now_ns;
  EXPECT_EQ(handler.propose(input, evidence).hold, HoldDirective::ReleaseWhenStopped);
}
TEST(SignalHandler, PermissionLostBeforeTheStopPointStillHoldsShortOfTheCrosswalk)
{
  SignalHandler handler({uamc_course::StopRule::Signal, 2.0, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 3.0, 0.10);
  // Green inside the hold zone, but the front (0.50 + 0.30 m) is still short of the stop point.
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.50, 2}, 0.50};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Green;
  evidence.signal_stamp_ns = input.now_ns;
  evidence.exit = uamc_assessment::Coverage::Clear;
  evidence.exit_stamp_ns = input.now_ns;
  ASSERT_EQ(handler.propose(input, evidence).hold, HoldDirective::ReleaseWhenStopped);
  input.now_ns += 30'000'000;
  evidence.signal = SignalAspect::Red;
  evidence.signal_stamp_ns = input.now_ns;
  EXPECT_EQ(handler.propose(input, evidence).hold, HoldDirective::Wait);
}
TEST(SignalHandler, UsesConfiguredEvidenceTimeout)
{
  SignalHandler handler({uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16, 0.30, 100'000'000, 2.0, 0.10);
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.35, 2}, 0.35};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Green;
  evidence.signal_stamp_ns = input.now_ns - 150'000'000;
  evidence.exit = uamc_assessment::Coverage::Clear;
  evidence.exit_stamp_ns = input.now_ns;
  EXPECT_EQ(handler.propose(input, evidence).hold, HoldDirective::Wait);
}
TEST(SignalHandler, GreenAndCameraLineCannotReleaseWithoutALocalisedRoute)
{
  SignalHandler handler({uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 2.0, 0.10);
  HandlerInput input{5'000'000'000, std::nullopt, std::nullopt, 0.35};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Green;
  evidence.signal_stamp_ns = input.now_ns;
  evidence.exit = uamc_assessment::Coverage::Clear;
  evidence.exit_stamp_ns = input.now_ns;
  const auto proposal = handler.propose(input, evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  // A startup wait for the route is not the hold at the signal.
  EXPECT_STREQ(proposal.narrative.activity, "waiting_route");
}
TEST(SignalHandler, RedTurningGreenWaitsForMeasuredStandstillDwell)
{
  TaskRunner<RouteEvidence> runner("signal", {"signal"},
    [](std::string_view, double, std::size_t) {
      return std::make_unique<SignalHandler>(
        ExpectedStop{uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 2.0, 0.10);
    }, 0.16, 0.015, 0.45);
  const RouteCursor route{0, 0.0, 0.35, 2};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Red;
  evidence.exit = uamc_assessment::Coverage::Clear;
  auto now = int64_t{5'000'000'000};
  evidence.signal_stamp_ns = evidence.exit_stamp_ns = now;
  EXPECT_EQ(runner.tick(now, route, 0.35, evidence, std::nullopt, 0.0).outcome.state,
    TaskState::Hold);
  MeasuredMotion motion{now + 10'000'000, 0.0};
  runner.observe_motion(motion, false);
  evidence.signal = SignalAspect::Green;
  now += 100'000'000;
  evidence.signal_stamp_ns = evidence.exit_stamp_ns = now;
  motion.stamp_ns = now;
  runner.observe_motion(motion, true);
  EXPECT_EQ(runner.tick(now, route, 0.35, evidence, motion, 0.0).outcome.state,
    TaskState::Hold);
  now += 200'000'000;
  motion.stamp_ns = now;
  runner.observe_motion(motion, true);
  now += 200'000'000;
  evidence.signal_stamp_ns = evidence.exit_stamp_ns = now;
  motion.stamp_ns = now;
  runner.observe_motion(motion, true);
  EXPECT_EQ(runner.tick(now, route, 0.35, evidence, motion, 0.0).outcome.state,
    TaskState::Travel);
}
TEST(SignalHandler, InvalidPermissionBeforeEntryAlwaysHolds)
{
  const auto check = [](RouteEvidence evidence) {
      SignalHandler handler({uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16, 0.30, 350'000'000, 2.0, 0.10);
      HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.69, 2}, 0.69};
      return handler.propose(input, evidence).hold;
    };
  RouteEvidence evidence;
  evidence.signal_stamp_ns = evidence.exit_stamp_ns = 5'000'000'000;
  evidence.exit = uamc_assessment::Coverage::Clear;
  for (auto aspect : {SignalAspect::Red, SignalAspect::Yellow, SignalAspect::Unknown}) {
    evidence.signal = aspect;
    EXPECT_EQ(check(evidence), HoldDirective::Wait);
  }
  evidence.signal = SignalAspect::Green;
  evidence.signal_stamp_ns = 4'649'999'999;
  EXPECT_EQ(check(evidence), HoldDirective::Wait);
  evidence.signal_stamp_ns = 5'000'000'000;
  evidence.exit_stamp_ns = 4'649'999'999;
  EXPECT_EQ(check(evidence), HoldDirective::Wait);
  evidence.exit_stamp_ns = 5'000'000'000;
  for (auto coverage : {uamc_assessment::Coverage::Unknown, uamc_assessment::Coverage::Occupied}) {
    evidence.exit = coverage;
    EXPECT_EQ(check(evidence), HoldDirective::Wait);
  }
}
TEST(SignalHandler, HandsOnOnlyWhenTheRearClearsTheExit)
{
  SignalHandler handler({uamc_course::StopRule::Signal, 1.0}, 0.54, 0.16,
    0.30, 350'000'000, 2.0, 0.10);
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 0.71, 2}, 0.71};
  RouteEvidence evidence;
  evidence.signal = SignalAspect::Green;
  evidence.exit = uamc_assessment::Coverage::Clear;
  evidence.signal_stamp_ns = evidence.exit_stamp_ns = input.now_ns;
  handler.propose(input, evidence);
  input.along_track_m = 2.09;
  input.route->route_s_m = input.along_track_m;
  handler.propose(input, evidence);
  EXPECT_FALSE(handler.done());
  input.along_track_m = 2.11;
  input.route->route_s_m = input.along_track_m;
  handler.propose(input, evidence);
  EXPECT_TRUE(handler.done());
}
TEST(RouteFinishHandler, HoldsForMeasuredFinishOnlyNearTheRouteEnd)
{
  RouteFinishHandler handler(3.0, 0.20, 0.16);
  HandlerInput input{5'000'000'000, std::nullopt, RouteCursor{0, 0.0, 2.7, 2}, 2.7};
  EXPECT_EQ(handler.propose(input, {}).hold, HoldDirective::ReleaseWhenStopped);
  input.along_track_m = 2.81;
  input.route->route_s_m = input.along_track_m;
  EXPECT_EQ(handler.propose(input, {}).hold, HoldDirective::FinishWhenStopped);
  input.route.reset();
  EXPECT_EQ(handler.propose(input, {}).hold, HoldDirective::Wait);
}
}  // namespace uamc
