#include <gtest/gtest.h>

#include "uamc_mission/arbiter.hpp"

namespace uamc
{
namespace
{
Proposal cap(const char * handler, double speed, HandlerKind kind = HandlerKind::Constraint)
{
  Proposal proposal;
  proposal.handler = handler;
  proposal.kind = kind;
  proposal.speed_cap_mps = speed;
  proposal.narrative = {"driving", handler};
  return proposal;
}

Proposal hold(const char * handler, HoldDirective directive, HandlerKind kind = HandlerKind::Constraint)
{
  Proposal proposal;
  proposal.handler = handler;
  proposal.kind = kind;
  proposal.hold = directive;
  proposal.narrative = {"holding", handler};
  return proposal;
}

Proposal path(const char * handler, double steering, HandlerKind kind = HandlerKind::Maneuver)
{
  Proposal proposal;
  proposal.handler = handler;
  proposal.kind = kind;
  proposal.owns_path = true;
  proposal.steering_rad = steering;
  proposal.narrative = {"maneuver", handler};
  return proposal;
}

TEST(Arbiter, ANonNarratingCapWinsTheCapButNotTheNarrative)
{
  Proposal lane; lane.handler = "lane"; lane.phase = "lane_follow";
  lane.narrative = {"lane_follow", "Lane following"};
  auto zone = cap("speed_zone", 0.12); zone.narrates = false;
  const auto result = arbitrate({lane, zone}, 0.16, 0.0);
  EXPECT_DOUBLE_EQ(result.speed_mps, 0.12);
  EXPECT_EQ(result.cap_owner, "speed_zone");
  EXPECT_EQ(result.narrator, "lane");
  EXPECT_STREQ(result.narrative.reason, "Lane following");
}

TEST(Arbiter, ANarratingCapStillNarratesBesideALowerNonNarratingCap)
{
  auto zone = cap("speed_zone", 0.12); zone.narrates = false;
  const auto result = arbitrate({cap("bypass", 0.14), zone}, 0.16, 0.0);
  EXPECT_DOUBLE_EQ(result.speed_mps, 0.12);
  EXPECT_EQ(result.cap_owner, "speed_zone");
  EXPECT_EQ(result.narrator, "bypass");
}

TEST(Arbiter, AHoldOwnerStillNarratesOverANonNarratingCap)
{
  auto zone = cap("speed_zone", 0.12); zone.narrates = false;
  const auto result = arbitrate({hold("stop", HoldDirective::Wait), zone}, 0.16, 0.0);
  EXPECT_EQ(result.narrator, "stop");
  EXPECT_EQ(result.cap_owner, "speed_zone");
}

TEST(Arbiter, NoProposalsIsUncappedLaneDriving)
{
  const auto result = arbitrate({}, 0.16, 0.05);
  EXPECT_FALSE(result.speed_capped);
  EXPECT_DOUBLE_EQ(result.speed_mps, 0.16);
  EXPECT_EQ(result.hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(result.path_owner.empty());
  EXPECT_DOUBLE_EQ(result.steering_rad, 0.05);
  EXPECT_TRUE(result.error.empty());
}

TEST(Arbiter, TheLowestSpeedCapWinsAndNamesItsOwner)
{
  const auto result = arbitrate({cap("zone", 0.12), cap("stop_sign", 0.07), cap("crosswalk", 0.10)},
    0.16, 0.0);
  EXPECT_TRUE(result.speed_capped);
  EXPECT_DOUBLE_EQ(result.speed_mps, 0.07);
  EXPECT_EQ(result.cap_owner, "stop_sign");
  EXPECT_EQ(result.narrator, "stop_sign");
}

TEST(Arbiter, ACapAboveTheDefaultStillCountsAsTheCapOfRecord)
{
  // The arbiter takes the minimum of the caps; it does not raise the default.
  const auto result = arbitrate({cap("zone", 0.30)}, 0.16, 0.0);
  EXPECT_TRUE(result.speed_capped);
  EXPECT_DOUBLE_EQ(result.speed_mps, 0.30);
}

TEST(Arbiter, TheStrongestHoldWinsInTheDocumentedOrder)
{
  const HoldDirective ascending[] = {
    HoldDirective::ReleaseWhenStopped, HoldDirective::FinishWhenStopped, HoldDirective::Wait,
    HoldDirective::FaultWhenStopped, HoldDirective::ObstacleLost,
    HoldDirective::RequiredEvidenceLost};
  for (std::size_t i = 0; i + 1 < std::size(ascending); ++i) {
    EXPECT_LT(hold_strength(ascending[i]), hold_strength(ascending[i + 1])) << i;
    const auto result = arbitrate({hold("weak", ascending[i]), hold("strong", ascending[i + 1])},
      0.16, 0.0);
    EXPECT_EQ(result.hold, ascending[i + 1]) << i;
    EXPECT_EQ(result.hold_owner, "strong") << i;
    // Order in the list does not matter.
    const auto reversed = arbitrate({hold("strong", ascending[i + 1]), hold("weak", ascending[i])},
      0.16, 0.0);
    EXPECT_EQ(reversed.hold_owner, "strong") << i;
  }
}

TEST(Arbiter, AFinishDoesNotOutrankAnotherHandlersWait)
{
  const auto result = arbitrate({hold("finish", HoldDirective::FinishWhenStopped),
      hold("crosswalk", HoldDirective::Wait)}, 0.16, 0.0);
  EXPECT_EQ(result.hold, HoldDirective::Wait);
  EXPECT_EQ(result.hold_owner, "crosswalk");
}

TEST(Arbiter, EqualStrengthTiesGoToTheEarlierHandler)
{
  const auto holds = arbitrate({hold("first", HoldDirective::Wait), hold("second", HoldDirective::Wait)},
    0.16, 0.0);
  EXPECT_EQ(holds.hold_owner, "first");
  const auto caps = arbitrate({cap("first", 0.08), cap("second", 0.08)}, 0.16, 0.0);
  EXPECT_EQ(caps.cap_owner, "first");
}

TEST(Arbiter, ARequestForNoHoldNeverCountsAsTheHoldOwner)
{
  const auto result = arbitrate({cap("zone", 0.1)}, 0.16, 0.0);
  EXPECT_TRUE(result.hold_owner.empty());
}

TEST(Arbiter, ExactlyOneManeuverOwnsThePathAndSteers)
{
  const auto result = arbitrate({cap("zone", 0.12), path("bypass", 0.21)}, 0.16, 0.05);
  EXPECT_TRUE(result.error.empty());
  EXPECT_EQ(result.path_owner, "bypass");
  EXPECT_DOUBLE_EQ(result.steering_rad, 0.21);
}

TEST(Arbiter, TheLaneOwnsThePathWhenNoManeuverAsks)
{
  const auto result = arbitrate({cap("zone", 0.12)}, 0.16, 0.05);
  EXPECT_TRUE(result.path_owner.empty());
  EXPECT_DOUBLE_EQ(result.steering_rad, 0.05);
}

TEST(Arbiter, TwoManeuversClaimingThePathAreRejectedAsAFault)
{
  const auto result = arbitrate({path("bypass", 0.2), path("roundabout", -0.1), cap("zone", 0.1)},
    0.16, 0.0);
  EXPECT_NE(result.error.find("bypass"), std::string::npos);
  EXPECT_NE(result.error.find("roundabout"), std::string::npos);
  EXPECT_EQ(result.hold, HoldDirective::RequiredEvidenceLost);
  EXPECT_TRUE(result.path_owner.empty());
  EXPECT_EQ(result.proposals.size(), 3u);
}

TEST(Arbiter, AConstraintHandlerCannotOwnThePath)
{
  const auto result = arbitrate({path("zone", 0.2, HandlerKind::Constraint)}, 0.16, 0.0);
  EXPECT_FALSE(result.error.empty());
  EXPECT_EQ(result.hold, HoldDirective::RequiredEvidenceLost);
}

TEST(Arbiter, ADefiniteHoldOwnersSteeringBeatsThePathOwners)
{
  auto stop = hold("stop_sign", HoldDirective::Wait);
  stop.steering_rad = 0.03;
  const auto result = arbitrate({stop, path("bypass", 0.2)}, 0.16, 0.0);
  EXPECT_DOUBLE_EQ(result.steering_rad, 0.03);
}

TEST(Arbiter, OnlyThePathOwnersReverseReachesTheResult)
{
  auto backing = path("parking", 0.1);
  backing.reverse = true;
  EXPECT_TRUE(arbitrate({cap("zone", 0.12), backing}, 0.16, 0.0).reverse);
  // A handler that does not own the path cannot turn the car around.
  auto stray = cap("zone", 0.12);
  stray.reverse = true;
  EXPECT_FALSE(arbitrate({stray, path("parking", 0.1)}, 0.16, 0.0).reverse);
  EXPECT_FALSE(arbitrate({}, 0.16, 0.0).reverse);
}

TEST(Arbiter, AHoldOwnerNarratesBeforeACapOwner)
{
  const auto result = arbitrate({cap("zone", 0.1), hold("crosswalk", HoldDirective::Wait)}, 0.16, 0.0);
  EXPECT_EQ(result.narrator, "crosswalk");
  EXPECT_STREQ(result.narrative.reason, "crosswalk");
}

TEST(Arbiter, RestartStandstillIsOredAcrossProposals)
{
  auto restart = cap("obstacle", 0.1);
  restart.restart_standstill = true;
  EXPECT_TRUE(arbitrate({cap("zone", 0.2), restart}, 0.16, 0.0).restart_standstill);
  EXPECT_FALSE(arbitrate({cap("zone", 0.2)}, 0.16, 0.0).restart_standstill);
}

TEST(HandlerStack, ProposesInActivationOrderAndPrunesFinishedHandlers)
{
  struct Counter : RuleHandler<int>
  {
    Counter(const char * name, int ticks) : name_(name), ticks_(ticks) {}
    const char * id() const override {return name_;}
    HandlerKind kind() const override {return HandlerKind::Constraint;}
    Proposal propose(const HandlerInput & input, const int &) override
    {
      ++seen_;
      Proposal proposal;
      proposal.handler = name_;
      proposal.speed_cap_mps = static_cast<double>(input.now_ns);
      return proposal;
    }
    bool done() const override {return seen_ >= ticks_;}
    const char * name_;
    int ticks_;
    int seen_{0};
  };
  HandlerStack<int> stack;
  stack.add(std::make_unique<Counter>("short", 1));
  stack.add(std::make_unique<Counter>("long", 2));
  const HandlerInput input{7, std::nullopt, std::nullopt};
  auto proposals = stack.propose(input, 0);
  ASSERT_EQ(proposals.size(), 2u);
  EXPECT_EQ(proposals[0].handler, "short");
  EXPECT_DOUBLE_EQ(*proposals[0].speed_cap_mps, 7.0);
  stack.settle(input, 0, TaskDecision{TaskState::Travel, 0.1, std::nullopt, false, std::nullopt}, proposals);
  EXPECT_TRUE(proposals[0].done);
  EXPECT_FALSE(proposals[1].done);
  EXPECT_EQ(stack.prune(), 1u);
  EXPECT_EQ(stack.size(), 1u);
  EXPECT_EQ(stack.propose(input, 0).front().handler, "long");
}
// One narration path: a handler's narrative lives in its proposal; a settlement revises it there,
// and the tick's narrative follows when that handler is the narrator.
TEST(Arbiter, ASettlementRevisesTheHandlersNarrativeInItsProposalAndOnlyTheNarratorsTickLine)
{
  auto result = arbitrate({cap("zone", 0.12), hold("stop_sign", HoldDirective::Wait)}, 0.16, 0.0);
  ASSERT_EQ(result.narrator, "stop_sign");
  std::vector<Settlement> settlements(2);
  settlements[0].narrative = Narrative{"revised_zone", "zone moved on"};
  EXPECT_EQ(apply_settlements(settlements, result), nullptr);
  EXPECT_STREQ(result.proposals[0].narrative.activity, "revised_zone");
  EXPECT_STREQ(result.narrative.activity, "holding");  // the zone is not the narrator

  settlements[0].narrative.reset();
  settlements[1].narrative = Narrative{"released", "dwell over"};
  EXPECT_EQ(apply_settlements(settlements, result), nullptr);
  EXPECT_STREQ(result.proposals[1].narrative.activity, "released");
  EXPECT_STREQ(result.narrative.reason, "dwell over");
}

TEST(Arbiter, ASettlementFaultReplacesTheTickNarrativeAndIsReturned)
{
  auto result = arbitrate({hold("finish", HoldDirective::FinishWhenStopped)}, 0.16, 0.0);
  std::vector<Settlement> settlements(1);
  settlements[0].fault = "Measured standstill is outside the declared finish range";
  EXPECT_STREQ(apply_settlements(settlements, result),
    "Measured standstill is outside the declared finish range");
  EXPECT_STREQ(result.narrative.activity, "faulting");
  EXPECT_STREQ(result.proposals[0].narrative.reason,
    "Measured standstill is outside the declared finish range");
}
}  // namespace
}  // namespace uamc
