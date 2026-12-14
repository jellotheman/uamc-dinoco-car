#include "authority_rules.hpp"

#include "gtest/gtest.h"

#include <limits>

namespace
{
using namespace uamc::authority;
using uamc::task::Source;
using uamc::task::TaskDefinition;

builtin_interfaces::msg::Time at(int64_t ns)
{
  builtin_interfaces::msg::Time time;
  time.sec = static_cast<int32_t>(ns / 1000000000);
  time.nanosec = static_cast<uint32_t>(ns % 1000000000);
  return time;
}

TaskState state(
  int64_t stamp_ns, uint32_t epoch, int64_t since_ns, uint16_t phase_id, bool hold = false,
  double progress = 0.0)
{
  TaskState message;
  message.header.stamp = at(stamp_ns);
  message.header.frame_id = "base_link";
  message.handler = "handler";
  message.phase_id = phase_id;
  message.hold = hold;
  message.epoch = epoch;
  message.epoch_since = at(since_ns);
  message.progress_m = progress;
  return message;
}

TEST(RunDeadline, ZeroDisablesAndPositiveUsesTheOriginalSteadyStart)
{
  const uamc::SteadyClock::time_point start{};
  EXPECT_FALSE(run_deadline_at(start, 0.0));
  const auto expiry = run_deadline_at(start, 2.0);
  ASSERT_TRUE(expiry);
  EXPECT_EQ(*expiry, start + std::chrono::seconds(2));
  EXPECT_FALSE(start + std::chrono::seconds(2) < *expiry);
  EXPECT_GT(*run_deadline_at(start, 1e-15), start);
}

TEST(EpochOrder, TheFirstValidStateIsAccepted)
{
  EXPECT_EQ(order_task_state(nullptr, state(2000, 1, 1000, 3)), StateOrder::NewEpoch);
}

TEST(EpochOrder, MalformedStatesAreRejected)
{
  auto wrong_frame = state(2000, 1, 1000, 3);
  wrong_frame.header.frame_id = "map";
  EXPECT_EQ(order_task_state(nullptr, wrong_frame), StateOrder::Reject);
  auto beyond_fault = state(2000, 1, 1000, 3);
  beyond_fault.state = TaskState::STATE_FAULT + 1;
  EXPECT_EQ(order_task_state(nullptr, beyond_fault), StateOrder::Reject);
  EXPECT_EQ(order_task_state(nullptr, state(2000, 1, 1000, 3, false, -0.1)), StateOrder::Reject);
  EXPECT_EQ(order_task_state(nullptr, state(2000, 1, 0, 3)), StateOrder::Reject);
  EXPECT_EQ(order_task_state(nullptr, state(2000, 1, 3000, 3)), StateOrder::Reject);
}

TEST(EpochOrder, WithinAnEpochNothingChangesAndProgressMayOnlyRise)
{
  const auto previous = state(2000, 4, 1000, 3, false, 0.5);
  EXPECT_EQ(order_task_state(&previous, state(3000, 4, 1000, 3, false, 0.5)), StateOrder::SameEpoch);
  EXPECT_EQ(order_task_state(&previous, state(3000, 4, 1000, 3, false, 0.7)), StateOrder::SameEpoch);
  EXPECT_EQ(order_task_state(&previous, state(3000, 4, 1000, 3, false, 0.4)), StateOrder::Reject);
  EXPECT_EQ(order_task_state(&previous, state(3000, 4, 1000, 5)), StateOrder::Reject);
  EXPECT_EQ(order_task_state(&previous, state(3000, 4, 1000, 3, true, 0.5)), StateOrder::Reject);
  auto other_handler = state(3000, 4, 1000, 3, false, 0.5);
  other_handler.handler = "other";
  EXPECT_EQ(order_task_state(&previous, other_handler), StateOrder::Reject);
  EXPECT_EQ(order_task_state(&previous, state(3000, 4, 1500, 3, false, 0.5)), StateOrder::Reject);
}

TEST(EpochOrder, ARevisitAtAHigherEpochMayGoBackInPhaseButNotInProgress)
{
  const auto previous = state(2000, 4, 1000, 9, true, 5.0);
  EXPECT_EQ(order_task_state(&previous, state(3000, 5, 2500, 2, false, 5.0)), StateOrder::NewEpoch);
  EXPECT_EQ(order_task_state(&previous, state(3000, 5, 2500, 2, false, 6.0)), StateOrder::NewEpoch);
}

TEST(EpochOrder, ANewEpochMayNotLowerProgress)
{
  // The pre-Increment 3 gate refused any fall in progress; a new epoch does not excuse it.
  const auto previous = state(2000, 4, 1000, 9, true, 5.0);
  EXPECT_EQ(order_task_state(&previous, state(3000, 5, 2500, 2, false, 1.0)), StateOrder::Reject);
}

TEST(EpochOrder, AnEpochNeverGoesDownAndMustBeginAfterThePreviousState)
{
  const auto previous = state(2000, 4, 1000, 3);
  EXPECT_EQ(order_task_state(&previous, state(3000, 3, 2500, 4)), StateOrder::Reject);
  EXPECT_EQ(order_task_state(&previous, state(3000, 5, 1500, 4)), StateOrder::Reject);
  EXPECT_EQ(order_task_state(&previous, state(3000, 5, 2000, 4)), StateOrder::Reject);
  EXPECT_EQ(order_task_state(&previous, state(3000, 9, 2001, 4)), StateOrder::NewEpoch);
}

TEST(EpochOrder, ATimeThatDoesNotAdvanceIsRejected)
{
  const auto previous = state(2000, 4, 1000, 3);
  EXPECT_EQ(order_task_state(&previous, state(2000, 4, 1000, 3)), StateOrder::Reject);
  EXPECT_EQ(order_task_state(&previous, state(1500, 4, 1000, 3)), StateOrder::Reject);
}

TEST(Reverse, NeedsBothTheDefinitionAndTheLiveState)
{
  TaskDefinition forbidden;
  TaskDefinition parking;
  parking.reverse_allowed = true;
  TaskState allowing;
  allowing.reverse_allowed = true;
  const TaskState silent;
  EXPECT_FALSE(reverse_permitted(forbidden, nullptr));
  EXPECT_FALSE(reverse_permitted(forbidden, &allowing));
  EXPECT_FALSE(reverse_permitted(parking, nullptr));
  EXPECT_FALSE(reverse_permitted(parking, &silent));
  EXPECT_TRUE(reverse_permitted(parking, &allowing));
}

TEST(ReferenceGate, NeedsOneCurrentSourceAndNamesEveryDeclaredOneWhenNoneIs)
{
  ReferenceSources sources;
  sources.declare(Source::LaneTracker, "Lane");
  sources.declare(Source::Camera, "Course reference");  // stands in for a second source
  const int64_t now = 1'000'000'000;
  EXPECT_FALSE(sources.any_current(now, 0.35));
  EXPECT_EQ(sources.missing_reason(),
    "Lane or Course reference observation missing, invalid or stale");

  sources.find(Source::Camera)->sample.update(true, at(now - 100'000'000));
  EXPECT_TRUE(sources.any_current(now, 0.35));
  EXPECT_FALSE(sources.find(Source::LaneTracker)->current(now, 0.35));
  EXPECT_FALSE(sources.any_current(now + 1'000'000'000, 0.35));

  // An invalid delivery is not a current source.
  sources.find(Source::Camera)->sample.update(false, at(now - 50'000'000));
  EXPECT_FALSE(sources.any_current(now, 0.35));
}

TEST(ReferenceGate, ARequiredSourceMustBeCurrentEvenWhenAnotherIs)
{
  ReferenceSources sources;
  sources.declare(Source::CourseReference, "Course reference");
  sources.declare(Source::LaneTracker, "Lane");
  sources.require(Source::CourseReference);
  const int64_t now = 1'000'000'000;
  sources.find(Source::LaneTracker)->sample.update(true, at(now - 100'000'000));
  EXPECT_TRUE(sources.any_current(now, 0.35));
  EXPECT_FALSE(sources.usable(now, 0.35));
  EXPECT_EQ(sources.blocking_reason(now, 0.35),
    "Course reference observation missing, invalid or stale");

  sources.find(Source::CourseReference)->sample.update(true, at(now - 50'000'000));
  EXPECT_TRUE(sources.usable(now, 0.35));
  // The lane may drop out: the course reference carries the run.
  sources.find(Source::LaneTracker)->sample.update(false, at(now - 10'000'000));
  EXPECT_TRUE(sources.usable(now, 0.35));
  // A stale course reference blocks, however fresh the lane.
  sources.find(Source::LaneTracker)->sample.update(true, at(now));
  EXPECT_FALSE(sources.usable(now + 400'000'000, 0.35));
}

TEST(ReferenceGate, WithNothingRequiredUsableIsAnyCurrent)
{
  ReferenceSources sources;
  sources.declare(Source::LaneTracker, "Lane");
  const int64_t now = 1'000'000'000;
  EXPECT_FALSE(sources.usable(now, 0.35));
  EXPECT_EQ(sources.blocking_reason(now, 0.35), sources.missing_reason());
  sources.find(Source::LaneTracker)->sample.update(true, at(now - 100'000'000));
  EXPECT_TRUE(sources.usable(now, 0.35));
}

TEST(ReferenceGate, ARequestIsBoundToTheStampsOfTheSourceItNames)
{
  ReferenceSources sources;
  sources.declare(Source::LaneTracker, "Lane");
  sources.declare(Source::Camera, "Course reference");  // stands in for a second source
  sources.find(Source::LaneTracker)->remember(1000);
  sources.find(Source::Camera)->remember(2000);
  EXPECT_TRUE(sources.find(Source::LaneTracker)->has(at(1000)));
  EXPECT_FALSE(sources.find(Source::LaneTracker)->has(at(2000)));
  EXPECT_TRUE(sources.find(Source::Camera)->has(at(2000)));
  EXPECT_EQ(sources.find(std::string("unknown")), nullptr);
  EXPECT_EQ(sources.find(std::string("lane_tracker")), sources.find(Source::LaneTracker));
}
TEST(RouteFinish, RequiresCurrentLocalisedProgressNearTheDeclaredEnd)
{
  uamc_interfaces::msg::RouteProgress progress;
  progress.header.stamp = at(5'000'000'000);
  progress.status = progress.LOCALISED;
  progress.route_s_m = 9.9;
  EXPECT_TRUE(route_end_proven(progress, 10.0, 0.2, 5'100'000'000, 0.35, 4'900'000'000));
  progress.route_s_m = 9.7;
  EXPECT_FALSE(route_end_proven(progress, 10.0, 0.2, 5'100'000'000, 0.35, 4'900'000'000));
  progress.route_s_m = 9.9;
  EXPECT_FALSE(route_end_proven(progress, 10.0, 0.2, 5'400'000'000, 0.35, 4'900'000'000));
  EXPECT_FALSE(route_end_proven(progress, 10.0, 0.2, 5'100'000'000, 0.35, 5'000'000'001));
  progress.status = progress.LOST;
  EXPECT_FALSE(route_end_proven(progress, 10.0, 0.2, 5'100'000'000, 0.35, 4'900'000'000));
}

using Intent = uamc_interfaces::msg::DriveIntentV2;

uamc::Sample<Intent> intent_sample(int64_t stamp_ns, bool hold, double cap)
{
  Intent intent;
  intent.header.stamp = at(stamp_ns);
  intent.hold = hold;
  intent.speed_cap_mps = cap;
  uamc::Sample<Intent> sample;
  sample.update(intent, intent.header.stamp);
  return sample;
}

constexpr int64_t kNow = 5'000'000'000;
constexpr double kLimit = 0.35;

TEST(JoinedIntent, TheLatestIntentJoinsAStateWithTheSameStamp)
{
  const auto latest = intent_sample(kNow, false, 0.16);
  const auto joined = joined_intent(latest, intent_sample(kNow - 30'000'000, false, 0.30), at(kNow), kNow, kLimit);
  ASSERT_TRUE(joined);
  EXPECT_EQ(uamc::stamp_ns(joined->header.stamp), kNow);
  EXPECT_DOUBLE_EQ(joined->speed_cap_mps, 0.16);
}

TEST(JoinedIntent, AnIntentPublishedBeforeItsStateLeavesThePreviousPairJoined)
{
  // The mission publishes the intent, then the state. Between the two the latest intent is a tick
  // ahead of the state; the intent that matched the state is kept, at the lower of the two caps.
  const auto previous = intent_sample(kNow - 30'000'000, false, 0.16);
  const auto latest = intent_sample(kNow, false, 0.10);
  auto joined = joined_intent(latest, previous, at(kNow - 30'000'000), kNow, kLimit);
  ASSERT_TRUE(joined);
  EXPECT_EQ(uamc::stamp_ns(joined->header.stamp), kNow - 30'000'000);
  EXPECT_DOUBLE_EQ(joined->speed_cap_mps, 0.10);
  // It never raises the cap.
  joined = joined_intent(intent_sample(kNow, false, 0.30), previous, at(kNow - 30'000'000), kNow, kLimit);
  ASSERT_TRUE(joined);
  EXPECT_DOUBLE_EQ(joined->speed_cap_mps, 0.16);
}

TEST(JoinedIntent, ANewerHoldAppliesAtOnce)
{
  const auto previous = intent_sample(kNow - 30'000'000, false, 0.16);
  EXPECT_FALSE(joined_intent(intent_sample(kNow, true, 0.0), previous, at(kNow - 30'000'000), kNow, kLimit));
}

TEST(JoinedIntent, OnlyAnIntentThatMatchedTheStateAndIsCurrentIsKept)
{
  const auto latest = intent_sample(kNow, false, 0.16);
  // The state belongs to neither intent.
  EXPECT_FALSE(joined_intent(latest, intent_sample(kNow - 60'000'000, false, 0.16), at(kNow - 30'000'000), kNow, kLimit));
  // The previous intent is too old.
  EXPECT_FALSE(joined_intent(latest, intent_sample(kNow - 500'000'000, false, 0.16), at(kNow - 500'000'000),
    kNow, kLimit));
  // The state is ahead of both (its own intent has not arrived).
  EXPECT_FALSE(joined_intent(latest, intent_sample(kNow - 30'000'000, false, 0.16), at(kNow + 30'000'000),
    kNow, kLimit));
  // No intent at all.
  EXPECT_FALSE(joined_intent(uamc::Sample<Intent>{}, uamc::Sample<Intent>{}, at(kNow), kNow, kLimit));
}

constexpr double pi = 3.14159265358979323846;
const BayArea bay_s2{10.19, 0.546, 3.1416, 0.765, 0.35};
const CarFootprint footprint{0.30, 0.10, 0.125};
bool proven(double x, double y, double yaw)
{
  return bay_pose_proven(x, y, yaw, bay_s2, footprint, 0.01, 0.1396);
}
TEST(BayPose, ACentredCarInTheBayIsProven) {EXPECT_TRUE(proven(10.29, 0.546, pi));}
TEST(BayPose, ACarTooCloseToASideLineIsNot) {EXPECT_FALSE(proven(10.29, 0.546 + 0.045, pi));}
TEST(BayPose, ACarPastTheBackLineIsNot) {EXPECT_FALSE(proven(10.49, 0.546, pi));}
TEST(BayPose, ACarTurnedPastTheHeadingLimitIsNot) {EXPECT_FALSE(proven(10.29, 0.546, pi + 0.15));}
TEST(BayPose, TheHeadingWrapsAroundPi) {EXPECT_TRUE(proven(10.29, 0.546, -pi + 0.05));}
TEST(BayPose, ACarInAnotherBayIsNot) {EXPECT_FALSE(proven(10.29, 0.546 + 0.77, pi));}
TEST(BayPose, NonFiniteInputsAreNot)
{
  EXPECT_FALSE(proven(std::numeric_limits<double>::quiet_NaN(), 0.546, pi));
  EXPECT_FALSE(bay_pose_proven(10.29, 0.546, pi, {10.19, 0.546, pi, 0.0, 0.35},
    footprint, 0.01, 0.1396));
}
}  // namespace
