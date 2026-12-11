#include "gtest/gtest.h"
#include "uamc_mission/route_progress_cursor.hpp"

namespace
{
using uamc_interfaces::msg::RouteProgress;

RouteProgress progress(uint8_t status, const std::string & edge, double s)
{
  RouteProgress p;
  p.status = status;
  p.edge_id = edge;
  p.s_m = s;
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

TEST(RouteProgressCursor, NoCursorWithoutAPositionOrAUsableEdge)
{
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::UNINITIALISED, "1069", 0.4)));
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::LOST, "1069", 0.4)));
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::LOCALISED, "", 0.4)));
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::LOCALISED, "edge_12", 0.4)));
  EXPECT_FALSE(uamc::route_cursor_from_progress(progress(RouteProgress::LOCALISED, "70000", 0.4)));
}
}  // namespace
