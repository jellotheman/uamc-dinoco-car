#include <gtest/gtest.h>

#include "uamc_mission/route_lane_source.hpp"

namespace
{
using uamc::LaneFacts;
using uamc::LaneSourceLimits;
using uamc::choose_route_source;
using uamc::task::Source;

constexpr std::int64_t kNow = 10'000'000'000;
const std::vector<uamc_course::LaneSpan> kSpans{{"z_a", 0.0, 1.13}, {"z_b", 3.11, 7.33}};
const LaneSourceLimits kLimits{0.25, 0.20, 0.50};
const LaneFacts kFresh{kNow - 20'000'000, true};

TEST(RouteLaneSource, InsideASpanWithAFreshValidLaneTheLaneSteers)
{
  const auto choice = choose_route_source(kSpans, kLimits, 4.0, kFresh, kNow);
  EXPECT_EQ(choice.source, Source::LaneTracker);
  EXPECT_EQ(choice.reason, "Painted lane: steering by the lane camera");
}

TEST(RouteLaneSource, TheMarginsKeepTheLaneAwayFromBothEndsOfASpan)
{
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 3.30, kFresh, kNow).source, Source::CourseReference);
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 3.32, kFresh, kNow).source, Source::LaneTracker);
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 6.82, kFresh, kNow).source, Source::LaneTracker);
  const auto late = choose_route_source(kSpans, kLimits, 6.84, kFresh, kNow);
  EXPECT_EQ(late.source, Source::CourseReference);
  EXPECT_EQ(late.reason, "Outside the painted lane: steering by the course reference");
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 2.0, kFresh, kNow).source, Source::CourseReference);
}

TEST(RouteLaneSource, AMissingInvalidOrStaleLaneFallsBackWithItsReason)
{
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 4.0, LaneFacts{}, kNow).reason,
    "Lane observation missing: steering by the course reference");
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 4.0, LaneFacts{kNow, false}, kNow).reason,
    "Lane observation invalid: steering by the course reference");
  const auto stale = choose_route_source(kSpans, kLimits, 4.0, LaneFacts{kNow - 260'000'000, true}, kNow);
  EXPECT_EQ(stale.source, Source::CourseReference);
  EXPECT_EQ(stale.reason, "Lane observation stale: steering by the course reference");
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 4.0, LaneFacts{kNow - 240'000'000, true}, kNow).source,
    Source::LaneTracker);
}

TEST(RouteLaneSource, WithoutARoutePositionOrSpansTheCourseReferenceSteers)
{
  EXPECT_EQ(choose_route_source(kSpans, kLimits, std::nullopt, kFresh, kNow).reason,
    "Route position unavailable: steering by the course reference");
  EXPECT_EQ(choose_route_source({}, kLimits, 4.0, kFresh, kNow).source, Source::CourseReference);
}

// A 0.74 m span would leave a 0.04 m window after the 0.20 m and 0.50 m margins, so this one is 0.64 m.
TEST(RouteLaneSource, ASpanShorterThanBothMarginsIsNeverUsed)
{
  const std::vector<uamc_course::LaneSpan> short_span{{"z_east", 20.31, 20.95}};
  for (double s = 20.31; s <= 20.95; s += 0.01) {
    EXPECT_EQ(choose_route_source(short_span, kLimits, s, kFresh, kNow).source,
      Source::CourseReference) << s;
  }
}
}  // namespace
