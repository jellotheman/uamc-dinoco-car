#include <gtest/gtest.h>
#include "uamc_mission/speed_zone_handler.hpp"

namespace uamc
{
namespace
{
struct Rig
{
  SpeedZoneHandler handler{{{"z_speed", 10.0, 14.0, 0.12}}, {0.16, 0.24, 0.30, 0.10, 0.15}};
  std::int64_t now{0};
  Proposal tick(std::optional<double> s)
  {
    now += 100'000'000;
    std::optional<RouteCursor> route;
    if (s) {route = RouteCursor{0, 0.0, *s, 2};}
    return handler.propose({now, std::nullopt, route, s.value_or(0)}, {});
  }
};
TEST(SpeedZoneHandler, CapsFromTheFrontBumperBeforeTheZone)
{
  Rig r; EXPECT_FALSE(r.tick(9.54).speed_cap_mps);
  EXPECT_DOUBLE_EQ(*r.tick(9.56).speed_cap_mps, 0.12);
}
TEST(SpeedZoneHandler, HoldsTheCapUntilTheRearBumperHasLeft)
{
  Rig r; for (double s = 9.56; s < 14.20; s += 0.016) {r.tick(s);}
  EXPECT_TRUE(r.tick(14.20).speed_cap_mps);
  for (double s = 14.216; s < 14.26; s += 0.016) {r.tick(s);}
  EXPECT_FALSE(r.tick(14.26).speed_cap_mps);
}
TEST(SpeedZoneHandler, AForwardSnapDoesNotEndTheCapEarly)
{
  Rig r; EXPECT_TRUE(r.tick(13.0).speed_cap_mps);
  EXPECT_TRUE(r.tick(14.5).speed_cap_mps);
  for (int i = 0; i < 20; ++i) {EXPECT_TRUE(r.tick(14.5).speed_cap_mps);}
  for (int i = 0; i < 10; ++i) {r.tick(14.5);}
  EXPECT_FALSE(r.tick(14.5).speed_cap_mps);
}
TEST(SpeedZoneHandler, NoRouteKeepsTheLastState)
{
  Rig r; EXPECT_TRUE(r.tick(12.0).speed_cap_mps);
  for (int i = 0; i < 3; ++i) {EXPECT_TRUE(r.tick(std::nullopt).speed_cap_mps);}
  Rig outside; EXPECT_FALSE(outside.tick(9.0).speed_cap_mps);
  EXPECT_FALSE(outside.tick(std::nullopt).speed_cap_mps);
}
TEST(SpeedZoneHandler, ALimitAtOrAboveCruiseCapsNothing)
{
  for (double limit : {0.16, 0.5}) {
    SpeedZoneHandler h({{"zone", 10, 14, limit}}, {0.16, 0.24, 0.3, 0.1, 0.15});
    EXPECT_FALSE(h.propose({0, std::nullopt, RouteCursor{0, 0, 12, 2}, 12}, {}).speed_cap_mps);
    EXPECT_FALSE(h.done());
  }
}
TEST(SpeedZoneHandler, ItNeverNarratesAndIsNeverDone)
{
  Rig r; const auto p = r.tick(20.0);
  EXPECT_FALSE(p.narrates); EXPECT_EQ(p.kind, HandlerKind::Constraint);
  EXPECT_EQ(p.phase, "speed_zone"); EXPECT_FALSE(r.handler.done());
}
TEST(SpeedZoneHandler, TwoSpansInOrder)
{
  SpeedZoneHandler h({{"a", 10, 14, 0.12}, {"b", 20, 22, 0.10}},
    {0.16, 0.24, 0.3, 0.1, 0.15});
  const auto tick = [&](std::int64_t ns, double s) {
      return h.propose({ns, std::nullopt, RouteCursor{0, 0, s, 2}, s}, {});
    };
  EXPECT_DOUBLE_EQ(*tick(0, 12).speed_cap_mps, 0.12);
  EXPECT_FALSE(tick(20'000'000'000LL, 16).speed_cap_mps);
  EXPECT_DOUBLE_EQ(*tick(40'000'000'000LL, 21).speed_cap_mps, 0.10);
}
}  // namespace
}  // namespace uamc
