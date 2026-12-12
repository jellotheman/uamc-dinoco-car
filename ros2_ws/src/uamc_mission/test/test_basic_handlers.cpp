#include <gtest/gtest.h>

#include "basic_test_session.hpp"

#include "uamc_mission/basic_handlers.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
using uamc::task::handler_kind::Bypass;
using uamc::task::handler_kind::Crosswalk;
using uamc::task::handler_kind::FinishMarker;
using uamc::task::handler_kind::StopLine;

constexpr std::int64_t T0 = 5'000'000'000;  // injected time, not a clock

BasicEvidence evidence_at(double progress)
{
  BasicEvidence evidence;
  evidence.progress_m = progress;
  evidence.features_current = true;
  evidence.scan_current = true;
  evidence.lane_steering_rad = 0.01;
  return evidence;
}

// What the Basic policy hands a handler: no route, so the along-track position is the odometry.
HandlerInput at(
  std::int64_t now, const BasicEvidence & evidence, std::optional<std::int64_t> hold = std::nullopt)
{
  return {now, hold, std::nullopt, along_track(std::nullopt, evidence.progress_m)};
}

TaskDecision travel()
{
  return {TaskState::Travel, 0.16, std::nullopt, false, std::nullopt};
}

TaskDecision holding()
{
  return {TaskState::Hold, 0.0, 0.0, false, std::nullopt};
}

// --- The factory and each handler's own first phase ---------------------------------------

TEST(BasicHandlerFactory, BuildsEveryKindTheBasicDefinitionLists)
{
  BasicRunState run(test::basic_limits());
  for (const auto & kind : uamc::task::find_task("basic_heat")->handlers) {
    const auto handler = make_basic_handler(kind, run, 0.0);
    ASSERT_NE(handler, nullptr) << kind;
    EXPECT_EQ(kind, handler->id());
  }
  EXPECT_EQ(make_basic_handler("signal", run, 0.0), nullptr);
}

TEST(BasicHandlerFactory, EachHandlerStartsInItsOwnPhaseAtTheGivenProgress)
{
  BasicRunState run(test::basic_limits());
  const std::vector<std::pair<const char *, BasicPhase>> first = {
    {StopLine, BasicPhase::ApproachStop}, {Crosswalk, BasicPhase::ApproachCrosswalk},
    {Bypass, BasicPhase::ApproachObstruction}, {FinishMarker, BasicPhase::ApproachFinish}};
  for (const auto & [kind, phase] : first) {
    const auto handler = make_basic_handler(kind, run, 1.5);
    EXPECT_EQ(handler->phase(), phase) << kind;
    EXPECT_DOUBLE_EQ(handler->phase_start_m(), 1.5) << kind;
    EXPECT_FALSE(handler->done()) << kind;
  }
}

TEST(BasicHandlerFactory, OnlyTheBypassIsAManeuver)
{
  BasicRunState run(test::basic_limits());
  EXPECT_EQ(make_basic_handler(Bypass, run, 0.0)->kind(), HandlerKind::Maneuver);
  for (const auto kind : {StopLine, Crosswalk, FinishMarker}) {
    EXPECT_EQ(make_basic_handler(kind, run, 0.0)->kind(), HandlerKind::Constraint) << kind;
  }
}

// --- Stop sign -----------------------------------------------------------------------------

TEST(StopLineHandler, ApproachesAtABoundedSpeedWhileTheLineIsFar)
{
  BasicRunState run(test::basic_limits());
  StopLineHandler handler(run, 0.0);
  auto evidence = evidence_at(0.0);
  evidence.stop_line_m = 0.84;
  const auto proposal = handler.propose(at(T0, evidence), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  ASSERT_TRUE(proposal.speed_cap_mps);
  EXPECT_NEAR(*proposal.speed_cap_mps, 0.16, 1e-12);
  EXPECT_FALSE(proposal.owns_path);
  EXPECT_STREQ(proposal.narrative.activity, "approach_stop");
  EXPECT_EQ(handler.phase(), BasicPhase::ApproachStop);
}

TEST(StopLineHandler, AnExpectedLineNeverSeenWithinTheSearchDistanceIsAFault)
{
  BasicRunState run(test::basic_limits());
  StopLineHandler handler(run, 0.0);
  auto evidence = evidence_at(0.70);
  const auto proposal = handler.propose(at(T0, evidence), evidence);
  ASSERT_NE(proposal.fault, nullptr);
  EXPECT_STREQ(proposal.fault, "Expected stop line was not observed on its approach");
  EXPECT_EQ(proposal.hold, HoldDirective::RequiredEvidenceLost);
}

TEST(StopLineHandler, ReachingTheLineStopsAndWaitsForClearanceAfterTheHoldBegan)
{
  BasicRunState run(test::basic_limits());
  StopLineHandler handler(run, 0.0);
  auto evidence = evidence_at(0.6);
  evidence.stop_line_m = 0.54;
  evidence.intersection = Coverage::Clear;
  evidence.intersection_stamp_ns = T0 - 1;
  // No hold yet: the clearance cannot be fresher than a hold that has not begun.
  auto proposal = handler.propose(at(T0, evidence), evidence);
  EXPECT_EQ(handler.phase(), BasicPhase::StopIntersection);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.narrative.reason, "Waiting for fresh intersection clearance");
  // A hold began at T0, but the clearance predates it.
  proposal = handler.propose(at(T0 + 100, evidence), evidence), evidence.intersection_stamp_ns = T0 - 1;
  proposal = handler.propose(at(T0 + 100, evidence, T0), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  // Clearance observed after the hold began releases, once the engine reports Travel.
  evidence.intersection_stamp_ns = T0 + 50;
  proposal = handler.propose(at(T0 + 200, evidence, T0), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_FALSE(handler.done());
  EXPECT_STREQ(proposal.narrative.activity, "stop_intersection");
  const auto settlement = handler.settle(at(T0 + 200, evidence, T0), evidence, travel());
  ASSERT_TRUE(settlement.narrative);
  EXPECT_STREQ(settlement.narrative->activity, "enter_intersection");
  EXPECT_TRUE(handler.done());  // the crosswalk handler takes over; this one owns no more phases
  // 0.6 progress + 0.54 line + 0.40 intersection + 0.10 rear footprint
  EXPECT_NEAR(run.prior_conflict_exit_m, 0.6 + 0.54 + 0.40 + 0.10, 1e-12);
}

TEST(StopLineHandler, AHeldReleaseDoesNotMoveOn)
{
  BasicRunState run(test::basic_limits());
  StopLineHandler handler(run, 0.0);
  auto evidence = evidence_at(0.6);
  evidence.stop_line_m = 0.54;
  evidence.intersection = Coverage::Clear;
  evidence.intersection_stamp_ns = T0 + 50;
  handler.propose(at(T0 + 200, evidence, T0), evidence);
  EXPECT_FALSE(handler.settle(at(T0 + 200, evidence, T0), evidence, holding()).narrative);
  EXPECT_EQ(handler.phase(), BasicPhase::StopIntersection);
  EXPECT_FALSE(handler.done());
}

TEST(StopLineHandler, WithoutRightOfWayItWaitsWhateverTheClearance)
{
  BasicLimits limits = test::basic_limits();
  limits.intersection_allowed = false;
  BasicRunState run(limits);
  StopLineHandler handler(run, 0.0);
  auto evidence = evidence_at(0.6);
  evidence.stop_line_m = 0.54;
  evidence.intersection = Coverage::Clear;
  evidence.intersection_stamp_ns = T0 + 50;
  const auto proposal = handler.propose(at(T0 + 200, evidence, T0), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.narrative.reason, "Waiting for intersection right of way");
}

TEST(StopLineHandler, LosingTheLineOrTheRegionalScanWhileStoppedFaults)
{
  BasicRunState run(test::basic_limits());
  StopLineHandler handler(run, 0.0);
  auto evidence = evidence_at(0.6);
  evidence.stop_line_m = 0.54;
  handler.propose(at(T0, evidence), evidence);  // enters STOP_INTERSECTION
  evidence.stop_line_m.reset();
  EXPECT_STREQ(handler.propose(at(T0 + 1, evidence), evidence).fault,
    "Stop line lost or outside the lawful stop position");
  evidence.stop_line_m = 0.54;
  evidence.regional_scan_current = false;
  EXPECT_STREQ(handler.propose(at(T0 + 2, evidence), evidence).fault,
    "Required intersection clearance observation lost");
}

// --- Crosswalk -----------------------------------------------------------------------------

// The state the stop sign handler leaves for the crosswalk handler.
BasicRunState run_after_intersection(double stop_line, double progress)
{
  BasicRunState run(test::basic_limits());
  run.prior_conflict_exit_m = progress + stop_line + run.limits.intersection_length_m +
    run.limits.footprint_rear_m;
  run.prior_conflict_visibility_m = progress + std::max(0.0, stop_line - 0.48);
  return run;
}

TEST(CrosswalkHandler, WaitsIfTheIntersectionClearanceIsLostBeforeEntry)
{
  auto run = run_after_intersection(0.54, 0.6);
  CrosswalkHandler handler(run, 0.6);
  auto evidence = evidence_at(0.9);
  evidence.stop_line_m = 0.30;
  evidence.intersection = Coverage::Occupied;
  const auto proposal = handler.propose(at(T0, evidence), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.narrative.activity, "enter_intersection");
  EXPECT_EQ(handler.phase(), BasicPhase::ApproachCrosswalk);
}

TEST(CrosswalkHandler, YieldsOutsideABlockedCrosswalkThenReleasesAfterTheHold)
{
  auto run = run_after_intersection(0.54, 0.6);
  CrosswalkHandler handler(run, 0.6);
  auto evidence = evidence_at(1.76);
  evidence.crosswalk_m = 0.54;
  evidence.crosswalk = Coverage::Occupied;
  evidence.crosswalk_stamp_ns = T0;
  auto proposal = handler.propose(at(T0, evidence, T0), evidence);
  EXPECT_EQ(handler.phase(), BasicPhase::YieldCrosswalk);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.narrative.reason, "Waiting outside occupied crosswalk");

  evidence.crosswalk = Coverage::Clear;
  evidence.crosswalk_stamp_ns = T0 + 10;
  proposal = handler.propose(at(T0 + 20, evidence, T0), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  const auto settlement = handler.settle(at(T0 + 20, evidence, T0), evidence, travel());
  ASSERT_TRUE(settlement.narrative);
  EXPECT_STREQ(settlement.narrative->activity, "enter_crosswalk");
  EXPECT_TRUE(handler.done());
}

TEST(CrosswalkHandler, ABumperStillInsideTheIntersectionIsNotALawfulYieldPosition)
{
  auto run = run_after_intersection(0.54, 0.6);
  CrosswalkHandler handler(run, 0.6);
  auto evidence = evidence_at(0.9);  // before the prior conflict's exit
  evidence.crosswalk_m = 0.54;
  const auto proposal = handler.propose(at(T0, evidence), evidence);
  EXPECT_STREQ(proposal.fault, "Crosswalk lost or outside the lawful yield position");
}

// --- Bypass maneuver -----------------------------------------------------------------------

BasicEvidence bypass_ready(double progress)
{
  auto evidence = evidence_at(progress);
  evidence.obstacle_contact_m = 0.48;
  evidence.bypass = Coverage::Clear;
  evidence.bypass_stamp_ns = T0 + 10;
  evidence.bypass_length_m = 2.57;
  evidence.bypass_steering_rad = 0.15;
  return evidence;
}

// A bypass handler on its way to the departure pose (it enters WAIT_BYPASS when the obstruction
// is within the hold distance).
struct BypassRun
{
  BasicRunState run{test::basic_limits()};
  BypassHandler handler{run, 2.8};

  // Departure: standstill, clearance newer than the hold, and the engine releases.
  void depart()
  {
    const auto evidence = bypass_ready(2.8);
    handler.propose(at(T0 + 20, evidence, T0), evidence);
    handler.settle(at(T0 + 20, evidence, T0), evidence, travel());
  }
};

TEST(BypassHandler, OwnsThePathOnlyWhenItDrivesTheBypassReference)
{
  BypassRun bypass;
  auto & handler = bypass.handler;
  auto evidence = bypass_ready(2.8);
  evidence.bypass = Coverage::Unknown;
  auto proposal = handler.propose(at(T0 + 20, evidence, T0), evidence);
  EXPECT_EQ(handler.phase(), BasicPhase::WaitBypass);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_FALSE(proposal.owns_path);

  evidence.bypass = Coverage::Clear;
  proposal = handler.propose(at(T0 + 20, evidence, T0), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(proposal.owns_path);
  EXPECT_EQ(proposal.kind, HandlerKind::Maneuver);
  EXPECT_DOUBLE_EQ(*proposal.steering_rad, 0.15);
  EXPECT_DOUBLE_EQ(*proposal.speed_cap_mps, 0.10);
}

TEST(BypassHandler, ADepartureNeedsAClearanceNewerThanTheHold)
{
  BypassRun bypass;
  auto evidence = bypass_ready(2.8);
  evidence.bypass_stamp_ns = T0 - 1;
  const auto proposal = bypass.handler.propose(at(T0 + 20, evidence, T0), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.narrative.reason, "Waiting for observed-clear bypass and return");
}

TEST(BypassHandler, ATaskThatProhibitsTheBypassOnlyWaits)
{
  BasicLimits limits = test::basic_limits();
  limits.bypass_allowed = false;
  BasicRunState run(limits);
  BypassHandler handler(run, 2.8);
  const auto ready = bypass_ready(2.8);
  const auto proposal = handler.propose(at(T0 + 20, ready, T0), ready);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.narrative.reason, "Task prohibits bypass");
}

TEST(BypassHandler, DepartureBeginsOnlyWhenTheEngineReleases)
{
  BypassRun bypass;
  auto & handler = bypass.handler;
  auto evidence = bypass_ready(2.8);
  handler.propose(at(T0 + 20, evidence, T0), evidence);
  EXPECT_FALSE(handler.settle(at(T0 + 20, evidence, T0), evidence, holding()).narrative);
  EXPECT_EQ(handler.phase(), BasicPhase::WaitBypass);

  handler.propose(at(T0 + 30, evidence, T0), evidence);
  const auto settlement = handler.settle(at(T0 + 30, evidence, T0), evidence, travel());
  ASSERT_TRUE(settlement.narrative);
  EXPECT_STREQ(settlement.narrative->activity, "bypass");
  EXPECT_EQ(handler.phase(), BasicPhase::Bypass);
  EXPECT_FALSE(handler.done());
}

TEST(BypassHandler, TracksTheReferenceThenReturnsToTheLaneAndHandsOnToTheFinish)
{
  BypassRun bypass;
  auto & handler = bypass.handler;
  bypass.depart();
  auto evidence = bypass_ready(3.5);
  auto proposal = handler.propose(at(T0, evidence), evidence);
  EXPECT_TRUE(proposal.owns_path);
  EXPECT_EQ(handler.phase(), BasicPhase::Bypass);

  // The bypass steering is lost mid-maneuver.
  evidence.bypass_steering_rad.reset();
  EXPECT_STREQ(handler.propose(at(T0 + 1, evidence), evidence).fault, "Required bypass tracking evidence lost");

  // The reference is driven out: the lane steers the return.
  evidence = bypass_ready(5.4);
  proposal = handler.propose(at(T0 + 100, evidence), evidence);
  EXPECT_FALSE(proposal.owns_path);
  EXPECT_EQ(handler.phase(), BasicPhase::VerifyLaneReturn);
  EXPECT_DOUBLE_EQ(*proposal.speed_cap_mps, 0.06);

  // A lane fit that is aligned but older than the return start does not verify it.
  evidence.lane_aligned = true;
  evidence.lane_stamp_ns = T0 + 100;
  proposal = handler.propose(at(T0 + 110, evidence), evidence);
  EXPECT_STREQ(proposal.narrative.activity, "verify_lane_return");
  EXPECT_EQ(handler.phase(), BasicPhase::VerifyLaneReturn);
  EXPECT_FALSE(handler.done());

  evidence.lane_stamp_ns = T0 + 120;
  proposal = handler.propose(at(T0 + 130, evidence), evidence);
  EXPECT_STREQ(proposal.narrative.activity, "lane_returned");
  EXPECT_STREQ(proposal.phase.c_str(), "APPROACH_FINISH");
  EXPECT_TRUE(handler.done());  // the finish marker handler takes over
}

TEST(BypassHandler, AReturnThatCannotBeVerifiedWithinTheTravelLimitFaults)
{
  BypassRun bypass;
  bypass.depart();
  const auto ready = bypass_ready(5.4);
  bypass.handler.propose(at(T0, ready), ready);  // the reference is driven out
  ASSERT_EQ(bypass.handler.phase(), BasicPhase::VerifyLaneReturn);
  auto evidence = evidence_at(5.4 + 0.20);
  EXPECT_STREQ(bypass.handler.propose(at(T0 + 1, evidence), evidence).fault, "Lane return could not be verified");
}

// --- Finish marker -------------------------------------------------------------------------

TEST(FinishMarkerHandler, FinishesOnlyInsideTheDeclaredWindow)
{
  BasicRunState run(test::basic_limits());
  FinishMarkerHandler handler(run, 6.0);
  auto evidence = evidence_at(6.1);
  evidence.finish_marker_m = 0.90;
  auto proposal = handler.propose(at(T0, evidence), evidence);
  EXPECT_STREQ(proposal.narrative.activity, "approach_finish");

  evidence.finish_marker_m = 0.50;  // inside 0.44..0.62
  proposal = handler.propose(at(T0 + 1, evidence), evidence);
  EXPECT_EQ(handler.phase(), BasicPhase::StopAtFinish);
  EXPECT_EQ(proposal.hold, HoldDirective::FinishWhenStopped);
  auto settlement = handler.settle(at(T0 + 1, evidence), evidence, {TaskState::Finish, 0.0, 0.0, false, std::nullopt});
  ASSERT_TRUE(settlement.narrative);
  EXPECT_STREQ(settlement.narrative->reason, "Basic course finish marker confirmed at measured standstill");

  evidence.finish_marker_m = 0.30;  // outside the window
  proposal = handler.propose(at(T0 + 2, evidence), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::FaultWhenStopped);
  settlement = handler.settle(
    at(T0 + 2, evidence), evidence, {TaskState::Fault, 0.0, 0.0, false, TaskFault::StopCriteriaUnmet});
  EXPECT_STREQ(settlement.fault, "Measured standstill is outside the declared finish range");
}

TEST(FinishMarkerHandler, ALostMarkerDuringTheStandstillFaults)
{
  BasicRunState run(test::basic_limits());
  FinishMarkerHandler handler(run, 6.0);
  auto evidence = evidence_at(6.1);
  evidence.finish_marker_m = 0.50;
  handler.propose(at(T0, evidence), evidence);  // enters STOP_AT_FINISH
  evidence.finish_marker_m.reset();
  const auto proposal = handler.propose(at(T0 + 1, evidence), evidence);
  EXPECT_STREQ(proposal.fault, "Declared finish marker lost during finish standstill");
}

// --- One stop position, one along-track number (T8f-b) -------------------------------------------

// A handler on a course: the overlay's stop line is expected 5.0 m along the route.
HandlerInput on_route_at(double route_s, std::int64_t now = T0, std::uint8_t status = 2)
{
  HandlerInput input{now, std::nullopt, RouteCursor{7, route_s, route_s, status}};
  input.along_track_m = along_track(input.route, 123.0);  // the odometry figure must be ignored
  return input;
}

TEST(AlongTrack, IsTheRoutePositionWhenThereIsARouteAndTheOdometryWhenThereIsNot)
{
  EXPECT_DOUBLE_EQ(along_track(std::nullopt, 2.5), 2.5);
  EXPECT_DOUBLE_EQ(along_track(RouteCursor{1, 0.3, 9.0, 2}, 2.5), 9.0);
}

TEST(StopLineHandler, OnACourseTheRouteGivesTheLineWhenTheCameraSeesNone)
{
  BasicRunState run(test::basic_limits());
  StopLineHandler handler(run, 3.0, ExpectedStop{uamc_course::StopRule::Stop, 5.0});
  auto evidence = evidence_at(0.0);
  evidence.stop_line_m.reset();
  // 1.4 m before the line by the route: the approach continues with no camera line.
  auto proposal = handler.propose(on_route_at(3.6), evidence);
  EXPECT_EQ(handler.phase(), BasicPhase::ApproachStop);
  EXPECT_EQ(proposal.fault, nullptr);
  EXPECT_STREQ(proposal.narrative.activity, "approach_stop");
  // The route margin makes the target 0.55 m away when the line is 0.70 m away:
  // still approach, then stop when the adjusted target reaches 0.53 m.
  proposal = handler.propose(on_route_at(4.30), evidence);
  EXPECT_EQ(handler.phase(), BasicPhase::ApproachStop);
  EXPECT_EQ(proposal.fault, nullptr);
  proposal = handler.propose(on_route_at(4.32), evidence);
  EXPECT_EQ(handler.phase(), BasicPhase::StopIntersection);
  EXPECT_EQ(proposal.fault, nullptr);
}

TEST(StopLineHandler, ACameraLineAwayFromTheExpectedPlaceDoesNotMoveTheStop)
{
  BasicRunState run(test::basic_limits());
  StopLineHandler handler(run, 3.0, ExpectedStop{uamc_course::StopRule::Stop, 5.0});
  auto evidence = evidence_at(0.0);
  evidence.stop_line_m = 0.30;  // a mark 0.30 m ahead while the route says 1.4 m
  const auto proposal = handler.propose(on_route_at(3.6), evidence);
  EXPECT_EQ(handler.phase(), BasicPhase::ApproachStop);
  ASSERT_TRUE(proposal.speed_cap_mps);
  EXPECT_STREQ(proposal.narrative.activity, "approach_stop");
}

TEST(StopLineHandler, ASignThatDisagreesWithTheCourseRuleHoldsAndNeverMovesTheStop)
{
  BasicRunState run(test::basic_limits());
  StopLineHandler handler(run, 3.0, ExpectedStop{uamc_course::StopRule::Yield, 5.0});
  auto evidence = evidence_at(0.0);
  evidence.stop_line_m = 1.30;
  evidence.confirmed_sign_type = "stop";
  auto proposal = handler.propose(on_route_at(3.7), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.narrative.activity, "sign_mismatch");
  EXPECT_EQ(handler.phase(), BasicPhase::ApproachStop);
  // The same sign, no longer disagreeing (or none): the approach goes on exactly as without it.
  evidence.confirmed_sign_type = "roundabout";
  proposal = handler.propose(on_route_at(3.7), evidence);
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  evidence.confirmed_sign_type.clear();
  const auto without = handler.propose(on_route_at(3.7), evidence);
  EXPECT_DOUBLE_EQ(*proposal.speed_cap_mps, *without.speed_cap_mps);
}

TEST(StopLineHandler, WithoutACourseASignIsNotChecked)
{
  BasicRunState run(test::basic_limits());
  StopLineHandler handler(run, 0.0);
  auto evidence = evidence_at(0.0);
  evidence.stop_line_m = 0.84;
  evidence.confirmed_sign_type = "stop";
  EXPECT_EQ(handler.propose(at(T0, evidence), evidence).hold, HoldDirective::ReleaseWhenStopped);
}

TEST(BasicHandlers, TheyReadTheAlongTrackPositionNotTheOdometry)
{
  // The crosswalk handler's search distance is travel along the track: a route position that
  // advanced 1.3 m since the start exhausts the 1.24 m search though the odometry says 0.
  BasicRunState run(test::basic_limits());
  CrosswalkHandler handler(run, 10.0);
  auto evidence = evidence_at(0.0);
  const auto proposal = handler.propose(on_route_at(11.3), evidence);
  ASSERT_NE(proposal.fault, nullptr);
  EXPECT_STREQ(proposal.fault, "Expected crosswalk was not observed on its approach");
}
}  // namespace
}  // namespace uamc
