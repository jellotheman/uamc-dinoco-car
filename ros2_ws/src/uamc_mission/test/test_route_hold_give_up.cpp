#include "gtest/gtest.h"
#include "uamc_mission/route_hold_give_up.hpp"

namespace
{
using namespace uamc;
constexpr int64_t second = 1000000000LL;
TaskDecision held{TaskState::Hold, 0.0, std::nullopt, false, std::nullopt};
ArbiterResult wait(const char * owner, const char * activity, const char * reason = "waiting")
{
  ArbiterResult result;
  result.hold = HoldDirective::Wait;
  result.hold_owner = owner;
  result.narrative = {activity, reason};
  return result;
}

TEST(RouteHoldGiveUp, EligibleWaitsExpireAtTheBoundary)
{
  for (const auto & pair : {std::pair{"signal", "waiting_signal"},
      std::pair{"crosswalk", "waiting_crosswalk"}, std::pair{"stop_line", "waiting_stop_line"},
      std::pair{"roundabout", "waiting_ring"}, std::pair{"bypass", "wait_bypass"},
      std::pair{"lane_obstacle", "waiting_obstacle"}, std::pair{"parking", "refused_bay"}}) {
    RouteHoldGiveUp policy(75 * second);
    auto result = wait(pair.first, pair.second);
    EXPECT_FALSE(policy.update(0, held, result));
    EXPECT_FALSE(policy.update(74 * second, held, result));
    EXPECT_EQ(policy.update(75 * second, held, result), "waiting");
  }
}

TEST(RouteHoldGiveUp, ReasonChangesDoNotResetAndExpiryLatches)
{
  RouteHoldGiveUp policy(75 * second);
  auto result = wait("parking", "refused_bay", "occupied");
  EXPECT_FALSE(policy.update(0, held, result));
  result.narrative.reason = "unknown";
  EXPECT_EQ(policy.update(75 * second, held, result), "unknown");
  result.hold = HoldDirective::ReleaseWhenStopped;
  EXPECT_EQ(policy.update(76 * second, held, result), "unknown");
}

TEST(RouteHoldGiveUp, ReleaseOwnerChangeAndClockRegressionResetContinuity)
{
  RouteHoldGiveUp policy(75 * second);
  auto result = wait("signal", "waiting_signal");
  EXPECT_FALSE(policy.update(10 * second, held, result));
  result.hold_owner = "parking"; result.narrative.activity = "refused_bay";
  EXPECT_FALSE(policy.update(80 * second, held, result));
  EXPECT_FALSE(policy.update(5 * second, held, result));
  result.hold = HoldDirective::ReleaseWhenStopped;
  EXPECT_FALSE(policy.update(80 * second, held, result));
  result.hold = HoldDirective::Wait;
  EXPECT_FALSE(policy.update(81 * second, held, result));
}

TEST(RouteHoldGiveUp, LosingEligibleProposalCannotStartATimer)
{
  Proposal signal;
  signal.handler = "signal";
  signal.hold = HoldDirective::Wait;
  signal.narrative = {"waiting_signal", "red"};
  Proposal stronger;
  stronger.handler = "safety";
  stronger.hold = HoldDirective::RequiredEvidenceLost;
  stronger.narrative = {"faulting", "input lost"};
  RouteHoldGiveUp policy(75 * second);
  auto losing = arbitrate({signal, stronger}, 0.2, 0.0);
  EXPECT_EQ(losing.hold_owner, "safety");
  EXPECT_FALSE(policy.update(0, held, losing));
  EXPECT_FALSE(policy.update(75 * second, held, losing));
  auto winning = arbitrate({signal}, 0.2, 0.0);
  EXPECT_FALSE(policy.update(76 * second, held, winning));
  EXPECT_EQ(policy.update(151 * second, held, winning), "red");
}

TEST(RouteHoldGiveUp, DisabledAndIneligibleSelectionsNeverExpire)
{
  auto result = wait("parking", "refused_bay");
  RouteHoldGiveUp disabled(0);
  EXPECT_FALSE(disabled.update(0, held, result));
  EXPECT_FALSE(disabled.update(100 * second, held, result));
  RouteHoldGiveUp policy(second);
  result.narrative.activity = "positioning";
  EXPECT_FALSE(policy.update(0, held, result));
  EXPECT_FALSE(policy.update(100 * second, held, result));
  result.narrative.activity = "refused_bay";
  TaskDecision travel{TaskState::Travel, 0.1, std::nullopt, false, std::nullopt};
  EXPECT_FALSE(policy.update(101 * second, travel, result));
  EXPECT_FALSE(policy.update(103 * second, held, result));
}
}
