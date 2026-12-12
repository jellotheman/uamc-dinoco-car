#include <gtest/gtest.h>

#include "basic_test_session.hpp"

#include "uamc_mission/basic_policy.hpp"
#include <stdexcept>
#include <string>
#include <vector>

#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
class BasicRun
{
public:
  explicit BasicRun(
    BasicLimits limits = test::basic_limits(),
    std::vector<std::string> handlers = uamc::task::find_task("basic_heat")->handlers)
  : policy(limits, std::move(handlers))
  {
    evidence.features_current = true;
    evidence.scan_current = true;
    evidence.lane_steering_rad = 0.01;
  }

  BasicDecision tick(double speed = 0.0, std::int64_t elapsed_ns = 100'000'000)
  {
    now += elapsed_ns;
    evidence.motion = MeasuredMotion{now, speed};
    evidence.lane_stamp_ns = lane_stamp_override.value_or(now);
    evidence.intersection_stamp_ns = clearance_stamp_override.value_or(now);
    evidence.crosswalk_stamp_ns = clearance_stamp_override.value_or(now);
    evidence.bypass_stamp_ns = clearance_stamp_override.value_or(now);
    policy.observe_motion(evidence.motion, elapsed_ns <= 350'000'000);
    return policy.step(now, evidence);
  }

  BasicDecision dwell()
  {
    auto result = tick();
    for (int i = 0; i < 5; ++i) {
      result = tick();
    }
    return result;
  }

  void park_at_stop_line()
  {
    evidence.stop_line_m = 0.84;
    ASSERT_EQ(tick(0.16).task.state, TaskState::Travel);
    evidence.progress_m = 0.61;
    evidence.stop_line_m = 0.54;
    EXPECT_EQ(tick(0.05).phase, BasicPhase::StopIntersection);
  }

  void park_at_crosswalk()
  {
    park_at_stop_line();
    evidence.intersection = Coverage::Clear;
    ASSERT_EQ(dwell().phase, BasicPhase::ApproachCrosswalk);
    evidence.stop_line_m.reset();
    evidence.progress_m = 1.52;
    evidence.crosswalk_m = 0.78;
    EXPECT_EQ(tick(0.12).task.state, TaskState::Travel);
    evidence.progress_m = 1.76;
    evidence.crosswalk_m = 0.54;
    evidence.crosswalk = Coverage::Occupied;
    EXPECT_EQ(tick(0.05).phase, BasicPhase::YieldCrosswalk);
  }

  void park_at_obstruction()
  {
    park_at_crosswalk();
    evidence.crosswalk = Coverage::Clear;
    ASSERT_EQ(dwell().phase, BasicPhase::ApproachObstruction);
    evidence.crosswalk_m.reset();
    evidence.progress_m = 2.55;
    evidence.obstacle_contact_m = 0.75;
    EXPECT_EQ(tick(0.1).task.state, TaskState::Travel);
    evidence.progress_m = 2.80;
    evidence.obstacle_contact_m = 0.48;
    EXPECT_EQ(tick(0.03).phase, BasicPhase::WaitBypass);
    evidence.bypass_length_m = 2.57;
    evidence.bypass_steering_rad = 0.15;
  }

  BasicPolicy policy;
  BasicEvidence evidence;
  std::int64_t now{1'000'000'000};
  std::optional<std::int64_t> lane_stamp_override;
  std::optional<std::int64_t> clearance_stamp_override;
};

// The policy hands every handler one along-track position (T8f-b): the route's when the evidence
// has a route cursor, the odometry's when it has not. The odometry figure is not consulted then.
TEST(BasicPolicy, HandlersGetTheRoutePositionWhenThereIsARouteAndTheOdometryWhenThereIsNot)
{
  BasicRun run;
  run.evidence.progress_m = 0.0;
  EXPECT_EQ(run.tick(0.16).task.state, TaskState::Travel);
  // The odometry says 0.75 m of travel and no line has been seen: the search limit (0.70 m) is
  // spent. With a route cursor at 0.1 m, the odometry is ignored and the search goes on.
  run.evidence.progress_m = 0.75;
  run.evidence.route = RouteCursor{1, 0.1, 0.1, 2};
  EXPECT_NE(run.tick(0.16).phase, BasicPhase::Fault);
  run.evidence.route.reset();
  EXPECT_EQ(run.tick(0.16).phase, BasicPhase::Fault);
}

TEST(BasicPolicy, StopDwellCannotReplaceRightOfWayOrConflictClearance)
{
  BasicRun allowed;
  allowed.park_at_stop_line();
  EXPECT_EQ(allowed.dwell().task.state, TaskState::Hold);
  allowed.evidence.intersection = Coverage::Occupied;
  EXPECT_EQ(allowed.tick().task.state, TaskState::Hold);
  allowed.evidence.intersection = Coverage::Clear;
  allowed.clearance_stamp_override = 1'050'000'000;
  EXPECT_EQ(allowed.tick().task.state, TaskState::Hold);
  allowed.clearance_stamp_override.reset();
  EXPECT_EQ(allowed.tick().phase, BasicPhase::ApproachCrosswalk);

  BasicLimits limits = test::basic_limits();
  limits.intersection_allowed = false;
  BasicRun withheld(limits);
  withheld.park_at_stop_line();
  withheld.evidence.intersection = Coverage::Clear;
  auto decision = withheld.dwell();
  EXPECT_EQ(decision.task.state, TaskState::Hold);
  EXPECT_EQ(decision.phase, BasicPhase::StopIntersection);
  EXPECT_STREQ(decision.reason, "Waiting for intersection right of way");
}

TEST(BasicPolicy, CrossingRequiresFreshClearanceAndContinuousMeasuredStandstill)
{
  BasicRun run;
  run.park_at_crosswalk();
  EXPECT_EQ(run.dwell().task.state, TaskState::Hold);
  run.evidence.crosswalk = Coverage::Unknown;
  EXPECT_EQ(run.tick().task.state, TaskState::Hold);
  run.evidence.crosswalk = Coverage::Clear;
  EXPECT_EQ(run.tick(0.025).task.state, TaskState::Hold);
  EXPECT_EQ(run.tick().task.state, TaskState::Hold);
  EXPECT_EQ(run.tick(0.0, 500'000'000).task.state, TaskState::Hold);
  EXPECT_EQ(run.dwell().phase, BasicPhase::ApproachObstruction);

  // A newly occupied crossing cannot be entered on the earlier release.
  run.evidence.crosswalk = Coverage::Occupied;
  EXPECT_EQ(run.tick().task.state, TaskState::Hold);
}

TEST(BasicPolicy, ExpiredScanDuringHealthyWaitLatchesFaultAcrossRestoredEvidence)
{
  BasicRun run;
  run.park_at_crosswalk();
  ASSERT_EQ(run.dwell().task.state, TaskState::Hold);
  run.evidence.scan_current = false;
  const auto fault = run.tick();
  EXPECT_EQ(fault.phase, BasicPhase::Fault);
  EXPECT_EQ(fault.task.fault, TaskFault::RequiredEvidenceLost);
  run.evidence.scan_current = true;
  run.evidence.crosswalk = Coverage::Clear;
  const auto restored = run.dwell();
  EXPECT_EQ(restored.phase, BasicPhase::Fault);
  EXPECT_EQ(restored.task.state, TaskState::Fault);
  EXPECT_STREQ(restored.reason, fault.reason);
}

TEST(BasicPolicy, ExpiredPairedCrossingObservationFaultsWithRawSensorsPresent)
{
  BasicRun run;
  run.park_at_crosswalk();
  ASSERT_EQ(run.dwell().task.state, TaskState::Hold);
  run.evidence.regional_scan_current = false;
  const auto missing = run.tick();
  EXPECT_EQ(missing.task.state, TaskState::Fault);
  EXPECT_STREQ(missing.reason, "Required crossing occupancy observation lost");
  run.evidence.regional_scan_current = true;
  run.evidence.crosswalk = Coverage::Clear;
  EXPECT_EQ(run.dwell().task.state, TaskState::Fault);
}

TEST(BasicPolicy, ABypassRequiresBothPermissionAndCoverageOfTheCandidate)
{
  BasicRun allowed;
  allowed.park_at_obstruction();
  allowed.evidence.bypass = Coverage::Occupied;
  EXPECT_EQ(allowed.dwell().task.state, TaskState::Hold);
  allowed.evidence.bypass = Coverage::Clear;
  allowed.evidence.bypass_length_m.reset();
  EXPECT_EQ(allowed.tick().task.state, TaskState::Hold);
  allowed.evidence.bypass_length_m = 2.57;
  EXPECT_EQ(allowed.tick().phase, BasicPhase::Bypass);

  BasicLimits limits = test::basic_limits();
  limits.bypass_allowed = false;
  BasicRun prohibited(limits);
  prohibited.park_at_obstruction();
  prohibited.evidence.bypass = Coverage::Clear;
  const auto decision = prohibited.dwell();
  EXPECT_EQ(decision.phase, BasicPhase::WaitBypass);
  EXPECT_EQ(decision.task.state, TaskState::Hold);
  EXPECT_STREQ(decision.reason, "Task prohibits bypass");
}

TEST(BasicPolicy, FinishesAfterTheActualEventsAndAFreshlyObservedLaneReturn)
{
  BasicRun run;
  run.park_at_obstruction();
  run.evidence.bypass = Coverage::Clear;
  const auto depart = run.dwell();
  ASSERT_EQ(depart.phase, BasicPhase::Bypass);

  // Seeing the finish early or waiting at the departure pose proves no return.
  run.evidence.finish_marker_m = 0.54;
  run.evidence.lane_aligned = true;
  EXPECT_EQ(run.dwell().phase, BasicPhase::Bypass);
  run.lane_stamp_override = run.now;
  run.evidence.progress_m = 5.37;
  EXPECT_EQ(run.tick(0.08).phase, BasicPhase::VerifyLaneReturn);
  run.lane_stamp_override.reset();
  run.evidence.progress_m = 5.38;
  run.evidence.finish_marker_m = 0.62;
  const auto returned = run.tick(0.07);
  EXPECT_EQ(returned.phase, BasicPhase::ApproachFinish);
  EXPECT_STREQ(returned.handler, "finish_marker");

  run.evidence.progress_m = 5.46;
  run.evidence.finish_marker_m = 0.54;
  EXPECT_EQ(run.tick(0.04).phase, BasicPhase::StopAtFinish);
  EXPECT_EQ(run.tick(0.02).task.state, TaskState::Hold);
  EXPECT_EQ(run.dwell().task.state, TaskState::Finish);

  // A pending finish cannot survive losing the marker before confirmation.
  run.evidence.finish_marker_m.reset();
  EXPECT_EQ(run.tick().task.state, TaskState::Fault);
}

TEST(BasicPolicy, ABypassDepartureHoldsUntilTheRealignedCandidateIsRechecked)
{
  BasicRun run;
  run.park_at_obstruction();
  // The checked candidate is clear, but the departure still holds for the
  // measured standstill dwell before it may release.
  run.evidence.bypass = Coverage::Clear;
  EXPECT_EQ(run.tick().task.state, TaskState::Hold);
  // A lane realignment restarts the clearance check: the realigned candidate
  // against the same obstacle is not clear, so the departure stays held.
  run.evidence.bypass = Coverage::Occupied;
  EXPECT_EQ(run.tick().task.state, TaskState::Hold);
  EXPECT_EQ(run.tick().phase, BasicPhase::WaitBypass);
  // Fresh clearance of the realigned path releases the departure again.
  run.evidence.bypass = Coverage::Clear;
  EXPECT_EQ(run.dwell().phase, BasicPhase::Bypass);
}

TEST(BasicPolicy, LaneDriftMidBypassFaultsThroughTheLostTrackingEvidence)
{
  BasicRun run;
  run.park_at_obstruction();
  run.evidence.bypass = Coverage::Clear;
  ASSERT_EQ(run.dwell().phase, BasicPhase::Bypass);
  run.evidence.progress_m = 3.30;
  EXPECT_EQ(run.tick(0.06).phase, BasicPhase::Bypass);
  // The course drops its checked-path tracking evidence when the live lane
  // drifts beyond the checked path's own expectation; the bypass faults.
  run.evidence.bypass_steering_rad.reset();
  const auto fault = run.tick(0.06);
  EXPECT_EQ(fault.phase, BasicPhase::Fault);
  EXPECT_STREQ(fault.reason, "Required bypass tracking evidence lost");
  // The fault latches across restored steering evidence.
  run.evidence.bypass_steering_rad = 0.15;
  EXPECT_EQ(run.tick(0.06).phase, BasicPhase::Fault);
}

TEST(BasicPolicy, MissingExpectedFeatureCannotBePassedUsingProgressAlone)
{
  BasicRun run;
  run.evidence.crosswalk_m = 0.54;
  run.evidence.finish_marker_m = 0.54;
  EXPECT_EQ(run.tick(0.16).phase, BasicPhase::ApproachStop);
  run.evidence.progress_m = 0.71;
  EXPECT_EQ(run.tick(0.16).task.state, TaskState::Fault);
  run.evidence.stop_line_m = 0.54;
  EXPECT_EQ(run.dwell().task.state, TaskState::Fault);
}

TEST(BasicPolicy, StandstillBeyondTheFinishWindowCannotComplete)
{
  BasicRun run;
  run.park_at_obstruction();
  run.evidence.bypass = Coverage::Clear;
  ASSERT_EQ(run.dwell().phase, BasicPhase::Bypass);
  run.evidence.progress_m = 5.38;
  run.evidence.lane_aligned = true;
  run.evidence.finish_marker_m = 0.42;
  EXPECT_EQ(run.tick(0.04).phase, BasicPhase::VerifyLaneReturn);
  EXPECT_EQ(run.tick(0.04).task.state, TaskState::Hold);
  EXPECT_EQ(run.dwell().task.state, TaskState::Fault);
}
}  // namespace
TEST(BasicPolicy, RecordsTheLiveHandlersProposalAndTheArbitration)
{
  BasicRun run;
  run.evidence.stop_line_m = 0.84;
  const auto approach = run.tick(0.16);
  ASSERT_EQ(approach.arbiter.proposals.size(), 1u);
  EXPECT_EQ(approach.arbiter.proposals[0].handler, "stop_line");
  EXPECT_STREQ(approach.handler, "stop_line");
  EXPECT_TRUE(approach.arbiter.speed_capped);
  EXPECT_EQ(approach.arbiter.cap_owner, "stop_line");
  EXPECT_TRUE(approach.arbiter.path_owner.empty());

  run.park_at_obstruction();
  run.evidence.bypass = Coverage::Clear;
  const auto depart = run.dwell();
  ASSERT_EQ(depart.phase, BasicPhase::Bypass);
  EXPECT_STREQ(depart.handler, "bypass");
  // The departure tick is the one on which the path owner was asked for.
  const auto next = run.tick(0.1);
  EXPECT_EQ(next.arbiter.path_owner, "bypass");
  EXPECT_DOUBLE_EQ(next.arbiter.steering_rad, 0.15);
}

TEST(BasicPolicy, TheHandlerOfAPhaseIsStableSoAnEpochNeverChangesHandler)
{
  BasicRun run;
  run.park_at_crosswalk();
  EXPECT_STREQ(run.tick().handler, "crosswalk");
  EXPECT_STREQ(run.tick().handler, "crosswalk");
  run.evidence.regional_scan_current = false;
  const auto fault = run.tick();
  EXPECT_EQ(fault.phase, BasicPhase::Fault);
  EXPECT_STREQ(fault.handler, "run");
  EXPECT_STREQ(run.tick().handler, "run");
  EXPECT_EQ(run.tick().arbiter.proposals.front().handler, "run");
}

TEST(BasicPolicy, AHandlerKindThatDoesNotExistIsRefusedUpFront)
{
  EXPECT_THROW(BasicPolicy(test::basic_limits(), {"stop_line", "signal"}), std::invalid_argument);
  EXPECT_THROW(BasicPolicy(test::basic_limits(), {}), std::invalid_argument);
}

// The sequence lives in the policy, driven by the task definition's list: when a handler is done
// the next kind of the list starts, in the phase it begins with, at the progress the last one
// stopped at.
TEST(BasicPolicy, TheListOrderIsTheCourseSequenceAndEachHandlerStartsInItsOwnFirstPhase)
{
  BasicRun run;
  run.evidence.stop_line_m = 0.84;
  EXPECT_STREQ(run.tick(0.16).handler, "stop_line");
  run.park_at_crosswalk();
  EXPECT_STREQ(run.tick().handler, "crosswalk");
  run.evidence.crosswalk = Coverage::Clear;
  const auto handed_on = run.dwell();
  EXPECT_EQ(handed_on.phase, BasicPhase::ApproachObstruction);
  EXPECT_STREQ(handed_on.handler, "bypass");
}

TEST(BasicPolicy, AListThatStartsWithALaterHandlerStartsInThatHandlersFirstPhase)
{
  BasicRun run(test::basic_limits(), {"finish_marker"});
  run.evidence.finish_marker_m = 0.9;
  EXPECT_EQ(run.tick(0.16).phase, BasicPhase::ApproachFinish);
}

TEST(BasicPolicy, AListThatEndsBeforeTheFinishFaultsInsteadOfDriving)
{
  BasicRun run(test::basic_limits(), {"stop_line"});
  run.park_at_stop_line();
  run.evidence.intersection = Coverage::Clear;
  const auto handed_on = run.dwell();
  EXPECT_EQ(handed_on.phase, BasicPhase::Fault);
  EXPECT_EQ(run.tick().task.state, TaskState::Fault);
  EXPECT_STREQ(run.tick().reason, "The Basic handler list ended before the finish");
}

// What TaskState.finish_status says: in band only while the marker is inside the declared window.
TEST(BasicPolicy, TheFinishIsInBandOnlyWhileTheMarkerIsInsideTheWindow)
{
  const BasicLimits limits = test::basic_limits();
  BasicEvidence evidence;
  BasicDecision hold{{TaskState::Hold, 0.0, 0.0, false, std::nullopt}, BasicPhase::StopAtFinish,
    "stop_finish", "", "finish_marker", {}};
  evidence.finish_marker_m = 0.50;
  EXPECT_EQ(finish_status(hold, evidence, limits), FinishStatus::InBand);
  evidence.finish_marker_m = 0.44;
  EXPECT_EQ(finish_status(hold, evidence, limits), FinishStatus::InBand);
  evidence.finish_marker_m = 0.30;
  EXPECT_EQ(finish_status(hold, evidence, limits), FinishStatus::NotReached);
  evidence.finish_marker_m = 0.70;
  EXPECT_EQ(finish_status(hold, evidence, limits), FinishStatus::NotReached);
  evidence.finish_marker_m.reset();
  EXPECT_EQ(finish_status(hold, evidence, limits), FinishStatus::NotReached);

  evidence.finish_marker_m = 0.50;
  hold.task.state = TaskState::Finish;
  EXPECT_EQ(finish_status(hold, evidence, limits), FinishStatus::Proven);
  hold.task.state = TaskState::Travel;
  EXPECT_EQ(finish_status(hold, evidence, limits), FinishStatus::NotReached);
  hold.task.state = TaskState::Hold;
  hold.phase = BasicPhase::ApproachFinish;
  EXPECT_EQ(finish_status(hold, evidence, limits), FinishStatus::NotReached);
}
}  // namespace uamc
