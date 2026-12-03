#include "gtest/gtest.h"
#include "uamc_practice/task_policy.hpp"

namespace uamc
{
namespace
{
constexpr ContinuingEvidence clear{CourseCondition::Clear, true, true};
constexpr ContinuingEvidence blocked{CourseCondition::Blocked, true, true};

TEST(ContinuingTask, TravelsThenHoldsAtZeroWithTheSamePolicy)
{
  TaskPolicy policy(0.015, 0.45);
  const auto travel = policy.step_continuing(
    1'000'000'000, clear, MeasuredMotion{1'000'000'000, 0.16}, 0.16, 0.1);
  ASSERT_EQ(travel.state, TaskState::Travel);
  EXPECT_DOUBLE_EQ(travel.speed_mps, 0.16);

  const auto hold = policy.step_continuing(
    1'100'000'000, blocked, MeasuredMotion{1'100'000'000, 0.10}, 0.16, 0.2);
  EXPECT_EQ(hold.state, TaskState::Hold);
  EXPECT_DOUBLE_EQ(hold.speed_mps, 0.0);
  EXPECT_TRUE(hold.began_hold);
  EXPECT_EQ(hold.hold_steering_rad, 0.2);
  EXPECT_FALSE(hold.fault);
}

TEST(ContinuingTask, ResumesOnlyAfterCurrentClearancePermissionAndContinuousStandstill)
{
  TaskPolicy policy(0.015, 0.45);
  policy.step_continuing(1'100'000'000, blocked, MeasuredMotion{1'100'000'000, 0.1}, 0.16, 0.2);

  auto update = [&](std::int64_t stamp, double speed, ContinuingEvidence evidence, bool continuous) {
    const MeasuredMotion motion{stamp, speed};
    policy.observe_motion(motion, continuous);
    return policy.step_continuing(stamp, evidence, motion, 0.16, 0.3);
  };
  EXPECT_EQ(update(1'200'000'000, 0.0, clear, true).state, TaskState::Hold);
  EXPECT_EQ(update(1'400'000'000, 0.0, clear, true).state, TaskState::Hold);
  EXPECT_EQ(update(1'700'000'000, 0.0, clear, false).state, TaskState::Hold);
  EXPECT_EQ(update(1'900'000'000, 0.0, clear, true).state, TaskState::Hold);
  EXPECT_EQ(update(2'000'000'000, 0.016, clear, true).state, TaskState::Hold);
  EXPECT_EQ(update(2'100'000'000, 0.0, clear, true).state, TaskState::Hold);
  EXPECT_EQ(update(2'300'000'000, 0.0, clear, true).state, TaskState::Hold);
  EXPECT_EQ(update(2'549'999'999, 0.0, clear, true).state, TaskState::Hold);

  const auto uncertain = update(2'550'000'000, 0.0, {CourseCondition::Uncertain, true, true}, true);
  EXPECT_EQ(uncertain.state, TaskState::Hold);
  EXPECT_DOUBLE_EQ(uncertain.speed_mps, 0.0);
  EXPECT_EQ(uncertain.hold_steering_rad, 0.2);
  EXPECT_FALSE(uncertain.began_hold);
  EXPECT_FALSE(uncertain.fault);
  EXPECT_EQ(
    update(2'650'000'000, 0.0, {CourseCondition::Clear, false, true}, true).state, TaskState::Hold);

  const auto resumed = update(2'700'000'000, 0.0, clear, true);
  EXPECT_EQ(resumed.state, TaskState::Travel);
  EXPECT_DOUBLE_EQ(resumed.speed_mps, 0.16);
  EXPECT_FALSE(resumed.hold_steering_rad);
  EXPECT_FALSE(resumed.fault);

  // The next hold begins before another motion sample arrives. Its dwell
  // cannot borrow stillness measured for the previous hold.
  const MeasuredMotion last_standstill{2'700'000'000, 0.0};
  const auto repeated = policy.step_continuing(
    2'710'000'000, blocked, last_standstill, 0.16, 0.3);
  EXPECT_TRUE(repeated.began_hold);
  EXPECT_DOUBLE_EQ(repeated.speed_mps, 0.0);
  EXPECT_EQ(repeated.hold_steering_rad, 0.3);
  const auto still_held = policy.step_continuing(
    2'720'000'000, clear, last_standstill, 0.16, 0.3);
  EXPECT_EQ(still_held.state, TaskState::Hold);
  EXPECT_DOUBLE_EQ(still_held.speed_mps, 0.0);
  EXPECT_EQ(update(2'900'000'000, 0.0, clear, true).state, TaskState::Hold);
}

TEST(ContinuingTask, DelayedSampleAcquiredBeforeHoldCannotSeedStandstill)
{
  TaskPolicy policy(0.015, 0.45);
  policy.step_continuing(1'100'000'000, blocked, MeasuredMotion{1'000'000'000, 0.1}, 0.16, 0.2);

  policy.observe_motion(MeasuredMotion{1'050'000'000, 0.0}, true);
  policy.observe_motion(MeasuredMotion{1'300'000'000, 0.0}, true);
  const MeasuredMotion early{1'500'000'000, 0.0};
  policy.observe_motion(early, true);
  const auto hold = policy.step_continuing(early.stamp_ns, clear, early, 0.16, 0.3);
  ASSERT_EQ(hold.state, TaskState::Hold);
  EXPECT_DOUBLE_EQ(hold.speed_mps, 0.0);

  const MeasuredMotion qualified{1'750'000'000, 0.0};
  policy.observe_motion(qualified, true);
  EXPECT_EQ(
    policy.step_continuing(qualified.stamp_ns, clear, qualified, 0.16, 0.3).state,
    TaskState::Travel);
}

class ContinuingInputLoss : public ::testing::TestWithParam<bool> {};

TEST_P(ContinuingInputLoss, RecoveryAfterRequiredInputLossCannotResumeFaultedTask)
{
  TaskPolicy policy(0.015, 0.45);
  policy.step_continuing(1'100'000'000, blocked, MeasuredMotion{1'100'000'000, 0.1}, 0.16, 0.2);
  policy.observe_motion(MeasuredMotion{1'200'000'000, 0.0}, true);

  ContinuingEvidence missing = clear;
  std::optional<MeasuredMotion> feedback{MeasuredMotion{1'300'000'000, 0.0}};
  if (GetParam()) {
    missing.required_observations_current = false;
  } else {
    feedback.reset();
  }
  const auto fault = policy.step_continuing(1'300'000'000, missing, feedback, 0.16, 0.3);
  ASSERT_EQ(fault.state, TaskState::Fault);
  EXPECT_EQ(fault.fault, TaskFault::RequiredEvidenceLost);
  EXPECT_DOUBLE_EQ(fault.speed_mps, 0.0);

  for (const auto stamp : {1'500'000'000, 1'700'000'000, 1'900'000'000, 2'100'000'000}) {
    const MeasuredMotion stopped{stamp, 0.0};
    policy.observe_motion(stopped, true);
    const auto recovered = policy.step_continuing(stamp, clear, stopped, 0.16, 0.3);
    EXPECT_EQ(recovered.state, TaskState::Fault);
    EXPECT_EQ(recovered.fault, TaskFault::RequiredEvidenceLost);
    EXPECT_DOUBLE_EQ(recovered.speed_mps, 0.0);
  }
}

INSTANTIATE_TEST_SUITE_P(RequiredInputs, ContinuingInputLoss, ::testing::Bool());
}  // namespace
}  // namespace uamc
