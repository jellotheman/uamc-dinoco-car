#include "gtest/gtest.h"
#include "uamc_mission/qualification_policy.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
const DriveLimits limits{0.16, 0.12, 0.22, 0.32, 0.015, 0.45};

TEST(QualificationPolicy, CompletesAfterMovingApproachAndMeasuredDwell)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);

  const auto travel = policy.step(
    1'000'000'000, StopAssessment{975'000'000, 0.40, 0.10},
    MeasuredMotion{1'000'000'000, 0.16});
  EXPECT_DOUBLE_EQ(travel.speed_mps, 0.16);
  EXPECT_FALSE(travel.hold_steering_rad);
  EXPECT_EQ(travel.state, TaskState::Travel);

  const auto hold = policy.step(
    1'100'000'000, StopAssessment{1'075'000'000, 0.22, 0.20},
    MeasuredMotion{1'100'000'000, 0.10});
  EXPECT_TRUE(hold.began_hold);
  EXPECT_DOUBLE_EQ(hold.speed_mps, 0.0);
  EXPECT_EQ(hold.hold_steering_rad, 0.20);
  EXPECT_EQ(hold.state, TaskState::Hold);

  policy.observe_motion(MeasuredMotion{1'200'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'400'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'649'999'999, 0.015}, true);
  const auto waiting = policy.step(
    1'649'999'999, StopAssessment{1'625'000'000, 0.20, 0.30},
    MeasuredMotion{1'649'999'999, 0.015});
  EXPECT_FALSE(waiting.began_hold);
  EXPECT_DOUBLE_EQ(waiting.speed_mps, 0.0);
  EXPECT_EQ(waiting.hold_steering_rad, 0.20);
  EXPECT_EQ(waiting.state, TaskState::Hold);

  policy.observe_motion(MeasuredMotion{1'650'000'000, 0.015}, true);
  const auto finish = policy.step(
    1'650'000'000, StopAssessment{1'625'000'000, 0.20, 0.30},
    MeasuredMotion{1'650'000'000, 0.015});
  EXPECT_EQ(finish.state, TaskState::Finish);
}

TEST(QualificationPolicy, SlowsForOccupiedCorridorBeforeLatchingHold)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);

  const auto approach = policy.step(
    1'000'000'000, StopAssessment{975'000'000, 0.30, 0.10},
    MeasuredMotion{1'000'000'000, 0.16});
  EXPECT_DOUBLE_EQ(approach.speed_mps, 0.104);
  EXPECT_FALSE(approach.hold_steering_rad);

  const auto close = policy.step(
    1'100'000'000, StopAssessment{1'075'000'000, 0.24, 0.10},
    MeasuredMotion{1'100'000'000, 0.10});
  EXPECT_DOUBLE_EQ(close.speed_mps, 0.055);
  EXPECT_FALSE(close.hold_steering_rad);
  EXPECT_EQ(close.state, TaskState::Travel);
}

TEST(QualificationPolicy, AdjacentObjectContinuesAtCruiseAndClearsPriorApproach)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);

  policy.step(
    1'000'000'000, StopAssessment{975'000'000, 0.35, 0.10},
    MeasuredMotion{1'000'000'000, 0.16});
  const auto adjacent = policy.step(
    1'100'000'000, StopAssessment{1'075'000'000, std::nullopt, 0.10},
    MeasuredMotion{1'100'000'000, 0.10});
  EXPECT_DOUBLE_EQ(adjacent.speed_mps, 0.16);
  EXPECT_FALSE(adjacent.hold_steering_rad);
  EXPECT_EQ(adjacent.state, TaskState::Travel);

  policy.step(
    1'200'000'000, StopAssessment{1'175'000'000, 0.20, 0.20},
    MeasuredMotion{1'200'000'000, 0.0});
  policy.observe_motion(MeasuredMotion{1'300'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'550'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'800'000'000, 0.0}, true);
  const auto stop = policy.step(
    1'800'000'000, StopAssessment{1'775'000'000, 0.20, 0.20},
    MeasuredMotion{1'800'000'000, 0.0});
  EXPECT_EQ(stop.state, TaskState::Fault);
  EXPECT_EQ(stop.fault, TaskFault::StopCriteriaUnmet);
}

TEST(QualificationPolicy, FaultsOnlyWhenCurrentObstacleLossUsesRequestNewerThanHold)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);

  policy.step(
    1'100'000'000, StopAssessment{1'075'000'000, 0.20, -0.20},
    MeasuredMotion{1'100'000'000, 0.10});
  const auto same_request = policy.step(
    1'200'000'000, StopAssessment{1'100'000'000, std::nullopt, 0.20}, std::nullopt);
  EXPECT_DOUBLE_EQ(same_request.speed_mps, 0.0);
  EXPECT_EQ(same_request.hold_steering_rad, -0.20);
  EXPECT_EQ(same_request.state, TaskState::Hold);

  const auto newer_request = policy.step(
    1'300'000'000, StopAssessment{1'100'000'001, std::nullopt, 0.20}, std::nullopt);
  EXPECT_DOUBLE_EQ(newer_request.speed_mps, 0.0);
  EXPECT_EQ(newer_request.hold_steering_rad, -0.20);
  EXPECT_EQ(newer_request.state, TaskState::Fault);
  EXPECT_EQ(newer_request.fault, TaskFault::ObstacleLost);
}

TEST(QualificationPolicy, StaleEvidenceCannotFinishOrReleaseTheHold)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);

  policy.step(
    1'100'000'000, StopAssessment{1'075'000'000, 0.20, 0.20},
    MeasuredMotion{1'100'000'000, 0.10});
  policy.observe_motion(MeasuredMotion{1'200'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'450'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'700'000'000, 0.0}, true);

  const auto stale_assessment = policy.step(
    1'700'000'000, std::nullopt, MeasuredMotion{1'700'000'000, 0.0});
  EXPECT_EQ(stale_assessment.hold_steering_rad, 0.20);
  EXPECT_EQ(stale_assessment.state, TaskState::Hold);

  const auto stale_motion = policy.step(
    2'100'000'000, StopAssessment{2'075'000'000, 0.20, 0.30}, std::nullopt);
  EXPECT_EQ(stale_motion.hold_steering_rad, 0.20);
  EXPECT_EQ(stale_motion.state, TaskState::Hold);
}

TEST(QualificationPolicy, PendingFinishStillRequiresCurrentEvidenceAndFaultLatches)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);
  policy.step(
    1'100'000'000, StopAssessment{1'075'000'000, 0.20, 0.20},
    MeasuredMotion{1'100'000'000, 0.10});
  policy.observe_motion(MeasuredMotion{1'200'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'450'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'700'000'000, 0.0}, true);

  const auto finish = policy.step(
    1'700'000'000, StopAssessment{1'675'000'000, 0.20, 0.20},
    MeasuredMotion{1'700'000'000, 0.0});
  ASSERT_EQ(finish.state, TaskState::Finish);
  EXPECT_DOUBLE_EQ(finish.speed_mps, 0.0);

  EXPECT_EQ(policy.step(1'730'000'000, std::nullopt, std::nullopt).state, TaskState::Hold);
  const auto fault = policy.step(
    1'760'000'000, StopAssessment{1'735'000'000, std::nullopt, 0.30},
    MeasuredMotion{1'760'000'000, 0.0});
  ASSERT_EQ(fault.state, TaskState::Fault);
  EXPECT_EQ(fault.fault, TaskFault::ObstacleLost);

  const auto recovered = policy.step(
    1'790'000'000, StopAssessment{1'765'000'000, 0.20, 0.30},
    MeasuredMotion{1'790'000'000, 0.0});
  EXPECT_EQ(recovered.state, TaskState::Fault);
  EXPECT_DOUBLE_EQ(recovered.speed_mps, 0.0);
  EXPECT_EQ(recovered.fault, TaskFault::ObstacleLost);
}

struct ClearanceCase
{
  double clearance_m;
  TaskState state;
};

class QualificationFinishClearance : public ::testing::TestWithParam<ClearanceCase> {};

TEST_P(QualificationFinishClearance, RequiresClearanceInsideInclusiveFinishRange)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);

  policy.step(
    1'100'000'000, StopAssessment{1'075'000'000, 0.20, 0.20},
    MeasuredMotion{1'100'000'000, 0.10});
  policy.observe_motion(MeasuredMotion{1'200'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'450'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'700'000'000, 0.0}, true);
  const auto result = policy.step(
    1'700'000'000, StopAssessment{1'675'000'000, GetParam().clearance_m, 0.20},
    MeasuredMotion{1'700'000'000, 0.0});
  EXPECT_EQ(result.state, GetParam().state);
  if (GetParam().state == TaskState::Fault) {
    EXPECT_EQ(result.fault, TaskFault::StopCriteriaUnmet);
  }
}

INSTANTIATE_TEST_SUITE_P(
  ClearanceLimits, QualificationFinishClearance,
  ::testing::Values(
    ClearanceCase{0.119, TaskState::Fault},
    ClearanceCase{0.12, TaskState::Finish},
    ClearanceCase{0.32, TaskState::Finish},
    ClearanceCase{0.321, TaskState::Fault}));

TEST(QualificationPolicy, PreHoldStandstillDoesNotCountTowardDwell)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);

  policy.step(
    650'000'000, StopAssessment{625'000'000, 0.40, 0.20},
    MeasuredMotion{650'000'000, 0.10});
  policy.observe_motion(MeasuredMotion{700'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{950'000'000, 0.0}, true);
  const auto hold = policy.step(
    1'000'000'000, StopAssessment{975'000'000, 0.20, 0.20},
    MeasuredMotion{950'000'000, 0.0});
  EXPECT_TRUE(hold.began_hold);

  policy.observe_motion(MeasuredMotion{1'160'000'000, 0.0}, true);
  const auto waiting = policy.step(
    1'160'000'000, StopAssessment{1'135'000'000, 0.20, 0.20},
    MeasuredMotion{1'160'000'000, 0.0});
  EXPECT_EQ(waiting.state, TaskState::Hold);
}

enum class DwellInterruption {Gap, InvalidFeedback, Moving};

class QualificationDwell : public ::testing::TestWithParam<DwellInterruption> {};

TEST_P(QualificationDwell, QualifiesOnlyContinuousMeasuredStandstillAfterHold)
{
  QualificationPolicy policy(limits, uamc::task::find_task("obstacle_stop")->handlers);

  policy.step(
    1'100'000'000, StopAssessment{1'075'000'000, 0.20, 0.20},
    MeasuredMotion{1'100'000'000, 0.10});
  policy.observe_motion(MeasuredMotion{1'200'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'350'000'000, 0.0}, true);

  switch (GetParam()) {
    case DwellInterruption::Gap:
      policy.observe_motion(MeasuredMotion{1'725'000'000, 0.0}, false);
      break;
    case DwellInterruption::InvalidFeedback:
      policy.observe_motion(std::nullopt, false);
      // The adapter can reject the feedback frame for dwell while its speed
      // and timestamp are current. Qualifying an earlier dwell would be wrong.
      EXPECT_EQ(
        policy.step(
          1'720'000'000, StopAssessment{1'695'000'000, 0.20, 0.20},
          MeasuredMotion{1'720'000'000, 0.0}).state,
        TaskState::Hold);
      policy.observe_motion(MeasuredMotion{1'725'000'000, 0.0}, false);
      break;
    case DwellInterruption::Moving:
      policy.observe_motion(MeasuredMotion{1'500'000'000, 0.016}, true);
      policy.observe_motion(MeasuredMotion{1'725'000'000, 0.0}, true);
      break;
  }
  const auto waiting = policy.step(
    1'725'000'000, StopAssessment{1'700'000'000, 0.20, 0.20},
    MeasuredMotion{1'725'000'000, 0.0});
  EXPECT_EQ(waiting.state, TaskState::Hold);

  policy.observe_motion(MeasuredMotion{1'950'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{2'175'000'000, 0.0}, true);
  const auto finish = policy.step(
    2'175'000'000, StopAssessment{2'150'000'000, 0.20, 0.20},
    MeasuredMotion{2'175'000'000, 0.0});
  EXPECT_EQ(finish.state, TaskState::Finish);
}

INSTANTIATE_TEST_SUITE_P(
  DwellInterruptions, QualificationDwell,
  ::testing::Values(
    DwellInterruption::Gap, DwellInterruption::InvalidFeedback, DwellInterruption::Moving));
}  // namespace
}  // namespace uamc
