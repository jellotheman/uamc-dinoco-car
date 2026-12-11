#include <gtest/gtest.h>

#include <stdexcept>

#include "uamc_mission/qualification_policy.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
const DriveLimits limits{0.16, 0.12, 0.22, 0.32, 0.015, 0.45};
constexpr std::int64_t T0 = 1'000'000'000;

HandlerInput at(std::int64_t now, std::optional<std::int64_t> hold = std::nullopt)
{
  return {now, hold, std::nullopt};
}

QualificationEvidence seeing(double separation, double steering, std::int64_t stamp, double speed)
{
  return {StopAssessment{stamp, separation, steering}, MeasuredMotion{stamp, speed}};
}

TEST(ObstacleStopHandler, SlowsInProportionToTheGapToTheTarget)
{
  ObstacleStopHandler handler(limits);
  const auto proposal = handler.propose(at(T0), seeing(0.30, 0.10, T0 - 25'000'000, 0.16));
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_DOUBLE_EQ(*proposal.speed_cap_mps, 0.104);
  EXPECT_FALSE(proposal.owns_path);
  EXPECT_EQ(proposal.kind, HandlerKind::Constraint);
}

TEST(ObstacleStopHandler, HoldsAtTheTargetAndFinishesOnlyAfterAMovingApproachInTheBand)
{
  ObstacleStopHandler handler(limits);
  handler.propose(at(T0), seeing(0.40, 0.10, T0, 0.16));  // moving approach seen
  const auto closing = handler.propose(at(T0 + 100'000'000), seeing(0.22, 0.20, T0 + 100'000'000, 0.10));
  EXPECT_EQ(closing.hold, HoldDirective::FinishWhenStopped);
  EXPECT_DOUBLE_EQ(*closing.steering_rad, 0.20);
}

TEST(ObstacleStopHandler, AnApproachNeverSeenMovingCannotFinish)
{
  ObstacleStopHandler handler(limits);
  const auto proposal = handler.propose(at(T0), seeing(0.22, 0.0, T0, 0.0));
  EXPECT_EQ(proposal.hold, HoldDirective::FaultWhenStopped);
}

TEST(ObstacleStopHandler, OutsideTheBandAfterAMovingApproachFaultsWhenStopped)
{
  ObstacleStopHandler handler(limits);
  handler.propose(at(T0), seeing(0.40, 0.0, T0, 0.16));
  const auto proposal = handler.propose(at(T0 + 1), seeing(0.10, 0.0, T0 + 1, 0.1));
  EXPECT_EQ(proposal.hold, HoldDirective::FaultWhenStopped);
}

TEST(ObstacleStopHandler, AFreshFreeSampleAfterTheHoldBeganIsObstacleLost)
{
  ObstacleStopHandler handler(limits);
  const auto hold_started = T0;
  QualificationEvidence free_sample{StopAssessment{T0 + 10, std::nullopt, 0.0}, MeasuredMotion{T0 + 10, 0.0}};
  const auto proposal = handler.propose(at(T0 + 20, hold_started), free_sample);
  EXPECT_EQ(proposal.hold, HoldDirective::ObstacleLost);
  EXPECT_TRUE(proposal.restart_standstill);
}

TEST(ObstacleStopHandler, NoAssessmentHoldsAtZeroSteeringWhenAHoldIsInForce)
{
  ObstacleStopHandler handler(limits);
  const auto proposal = handler.propose(at(T0 + 20, T0), QualificationEvidence{});
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_DOUBLE_EQ(*proposal.steering_rad, 0.0);
  EXPECT_FALSE(proposal.restart_standstill);
}

TEST(QualificationPolicy, RecordsTheArbitrationOfItsLastTick)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);
  policy.step(T0, StopAssessment{T0 - 25'000'000, 0.40, 0.10}, MeasuredMotion{T0, 0.16});
  EXPECT_EQ(policy.arbiter().proposals.size(), 1u);
  EXPECT_EQ(policy.arbiter().narrator, "obstacle_stop");
  EXPECT_TRUE(policy.arbiter().speed_capped);
  EXPECT_EQ(policy.arbiter().hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(policy.arbiter().path_owner.empty());

  policy.step(T0 + 100'000'000, StopAssessment{T0 + 75'000'000, 0.22, 0.20}, MeasuredMotion{T0 + 100'000'000, 0.10});
  EXPECT_EQ(policy.arbiter().hold, HoldDirective::FinishWhenStopped);
  EXPECT_EQ(policy.arbiter().hold_owner, "obstacle_stop");
}
TEST(QualificationPolicy, BuildsItsHandlersFromTheDefinitionsListAndRefusesAnythingElse)
{
  EXPECT_NE(make_qualification_handler(uamc::task::handler_kind::ObstacleStop, limits), nullptr);
  EXPECT_EQ(make_qualification_handler("stop_sign", limits), nullptr);
  EXPECT_THROW(QualificationPolicy(limits, {}), std::invalid_argument);
  EXPECT_THROW(QualificationPolicy(limits, {"stop_sign"}), std::invalid_argument);
}

// Qualification narrates through the arbiter like every task: the tick's line is the narrator's.
TEST(QualificationPolicy, TheTicksNarrativeIsTheArbitersNotTheMissions)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);
  policy.step(T0, StopAssessment{T0 - 25'000'000, 0.40, 0.10}, MeasuredMotion{T0, 0.16});
  EXPECT_STREQ(policy.arbiter().narrative.activity, "driving");
  EXPECT_STREQ(policy.arbiter().narrative.reason, "Tracking camera lane");
  policy.step(T0 + 100'000'000, StopAssessment{T0 + 75'000'000, 0.22, 0.20},
    MeasuredMotion{T0 + 100'000'000, 0.10});
  EXPECT_STREQ(policy.arbiter().narrative.activity, "stopping");
}
}  // namespace
}  // namespace uamc
