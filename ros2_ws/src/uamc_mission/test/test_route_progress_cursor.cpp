#include "gtest/gtest.h"
#include "uamc_mission/route_progress_cursor.hpp"

namespace
{
using uamc_interfaces::msg::RouteProgress;

RouteProgress progress(uint8_t status, const std::string & edge, double s, double route_s = 0.0)
{
  RouteProgress p;
  p.status = status;
  p.edge_id = edge;
  p.s_m = s;
  p.route_s_m = route_s;
  return p;
}

TEST(RouteProgressCursor, CarriesTheEdgeAndTheDistanceAlongIt)
{
  const auto cursor = uamc::route_cursor_from_progress(progress(RouteProgress::LOCALISED, "1069", 0.4));
  ASSERT_TRUE(cursor);
  EXPECT_EQ(cursor->edge_id, 1069);
  EXPECT_DOUBLE_EQ(cursor->s_m, 0.4);
  EXPECT_TRUE(uamc::route_cursor_from_progress(progress(RouteProgress::ACQUIRING, "1", 0.0)));
  EXPECT_TRUE(uamc::route_cursor_from_progress(progress(RouteProgress::DEAD_RECKONING, "1", 0.0)));
}

TEST(RouteProgressCursor, CarriesTheRoutePositionAndStatusSoALoopsPassesAreDistinct)
{
  // The same edge on two laps: edge and s_m alone cannot tell them apart, route_s_m can.
  const auto first = uamc::route_cursor_from_progress(
    progress(RouteProgress::LOCALISED, "1069", 0.4, 3.1));
  const auto second = uamc::route_cursor_from_progress(
    progress(RouteProgress::DEAD_RECKONING, "1069", 0.4, 15.7));
  ASSERT_TRUE(first);
  ASSERT_TRUE(second);
  EXPECT_EQ(first->edge_id, second->edge_id);
  EXPECT_DOUBLE_EQ(first->s_m, second->s_m);
  EXPECT_DOUBLE_EQ(first->route_s_m, 3.1);
  EXPECT_DOUBLE_EQ(second->route_s_m, 15.7);
  EXPECT_EQ(first->status, RouteProgress::LOCALISED);
  EXPECT_EQ(second->status, RouteProgress::DEAD_RECKONING);
}

TEST(RouteProgressCursor, NoCursorWithoutAPositionOrAUsableEdge)
{
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::UNINITIALISED, "1069", 0.4)));
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::LOST, "1069", 0.4)));
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::LOCALISED, "", 0.4)));
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::LOCALISED, "edge_12", 0.4)));
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::LOCALISED, "70000", 0.4)));
}
}  // namespace
