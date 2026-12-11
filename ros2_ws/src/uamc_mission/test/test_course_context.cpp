#include <gtest/gtest.h>

#include "uamc_mission/course_context.hpp"
#include "uamc_mission/decision_record.hpp"

namespace uamc
{
namespace
{
TEST(CourseContext, WithoutACourseTodaysKeepRightDefaultsApply)
{
  const CourseContext course;
  EXPECT_EQ(course.traffic_side(), uamc_course::TrafficSide::KeepRight);
  EXPECT_EQ(course.bypass_side(), BypassSide::Left);
  EXPECT_TRUE(course.revision().empty());
}

Proposal named(const char * handler, HandlerKind kind)
{
  Proposal proposal;
  proposal.handler = handler;
  proposal.kind = kind;
  proposal.phase = "PHASE";
  proposal.narrative = {"act", "because"};
  return proposal;
}

TEST(DecisionRecord, CarriesEveryProposalAndTheWinningChoice)
{
  auto stop = named("stop_sign", HandlerKind::Constraint);
  stop.hold = HoldDirective::Wait;
  auto bypass = named("bypass", HandlerKind::Maneuver);
  bypass.owns_path = true;
  bypass.steering_rad = 0.1;
  bypass.speed_cap_mps = 0.1;
  bypass.done = true;
  const auto arbiter = arbitrate({stop, bypass}, 0.16, 0.0);

  uamc_interfaces::msg::RunIdentity identity;
  identity.run_id = "run";
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  const auto record = make_decision_record(stamp, identity, "basic_heat", "rev-1", 4, arbiter, true,
    uamc::task::Source::LaneTracker, "why");
  EXPECT_EQ(record.header.stamp.sec, 12);
  EXPECT_EQ(record.identity.run_id, "run");
  EXPECT_EQ(record.task_id, "basic_heat");
  EXPECT_EQ(record.epoch, 4u);
  EXPECT_EQ(record.course_revision, "rev-1");
  ASSERT_EQ(record.proposals.size(), 2u);
  EXPECT_EQ(record.proposals[0].handler_id, "stop_sign");
  EXPECT_EQ(record.proposals[0].kind, uamc_interfaces::msg::HandlerProposal::KIND_CONSTRAINT);
  EXPECT_TRUE(record.proposals[0].hold);
  EXPECT_FALSE(record.proposals[0].has_speed_cap);
  EXPECT_EQ(record.proposals[1].kind, uamc_interfaces::msg::HandlerProposal::KIND_MANEUVER);
  EXPECT_TRUE(record.proposals[1].wants_path);
  EXPECT_TRUE(record.proposals[1].done);
  EXPECT_DOUBLE_EQ(record.proposals[1].speed_cap_mps, 0.1);
  EXPECT_TRUE(record.speed_capped);
  EXPECT_EQ(record.cap_owner, "bypass");
  EXPECT_TRUE(record.hold);
  EXPECT_EQ(record.hold_owner, "stop_sign");
  EXPECT_EQ(record.path_owner, "bypass");
  EXPECT_EQ(record.reference_source, "lane_tracker");
  EXPECT_EQ(record.reason, "why");
}

TEST(DecisionRecord, TheLaneOwnsThePathByDefaultAndTheEngineCanHoldWithoutARequest)
{
  const auto arbiter = arbitrate({named("crosswalk", HandlerKind::Constraint)}, 0.16, 0.0);
  const auto record = make_decision_record(
    {}, {}, "t", "", 0, arbiter, true, uamc::task::Source::LaneTracker, "dwell");
  EXPECT_EQ(record.path_owner, "lane");
  EXPECT_TRUE(record.hold);
  EXPECT_EQ(record.hold_owner, "crosswalk");  // the dwell of the handler whose proposal narrates
  const auto free = make_decision_record(
    {}, {}, "t", "", 0, arbiter, false, uamc::task::Source::LaneTracker, "");
  EXPECT_FALSE(free.hold);
  EXPECT_TRUE(free.hold_owner.empty());
}
}  // namespace
}  // namespace uamc
