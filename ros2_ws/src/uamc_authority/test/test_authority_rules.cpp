#include "authority_rules.hpp"

#include "gtest/gtest.h"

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
}  // namespace
