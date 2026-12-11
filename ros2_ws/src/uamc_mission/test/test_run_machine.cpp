#include <gtest/gtest.h>

#include <limits>

#include "uamc_mission/run_machine.hpp"

namespace uamc
{
namespace
{
TEST(RunMachine, FollowsTheTaskDecisionsAndFaultIsSticky)
{
  RunMachine run;
  EXPECT_EQ(run.state(), RunState::Idle);
  EXPECT_FALSE(run.active());
  run.observe(TaskState::Hold);
  EXPECT_EQ(run.state(), RunState::Idle);  // nothing runs before Start

  run.start();
  EXPECT_EQ(run.state(), RunState::Driving);
  run.observe(TaskState::Hold);
  EXPECT_EQ(run.state(), RunState::Holding);
  run.observe(TaskState::Travel);
  EXPECT_EQ(run.state(), RunState::Driving);
  run.observe(TaskState::Fault);
  EXPECT_EQ(run.state(), RunState::Faulted);
  run.observe(TaskState::Travel);
  EXPECT_EQ(run.state(), RunState::Faulted);
  run.end();
  EXPECT_EQ(run.state(), RunState::Ended);
  EXPECT_FALSE(run.active());
  run.start();
  EXPECT_EQ(run.state(), RunState::Driving);
}

TEST(RunMachine, AFinishStaysPendingUntilTheRunEnds)
{
  RunMachine run;
  run.start();
  run.observe(TaskState::Finish);
  EXPECT_EQ(run.state(), RunState::Finishing);
  run.observe(TaskState::Hold);
  EXPECT_EQ(run.state(), RunState::Holding);  // a pending finish is re-evaluated
}

TEST(RouteCursor, WithoutARouteItCarriesOnlyRisingProgress)
{
  RouteCursorTracker cursor;
  cursor.observe_progress(0.4);
  cursor.observe_progress(0.3);
  cursor.observe_progress(std::numeric_limits<double>::quiet_NaN());
  EXPECT_DOUBLE_EQ(cursor.cursor().progress_m, 0.4);
  EXPECT_FALSE(cursor.cursor().on_route);
  EXPECT_FALSE(cursor.observe_route(1000, 0.1));
}

TEST(RouteCursor, ConsumesRouteProgressForwardOnly)
{
  RouteCursorTracker cursor;
  cursor.set_route({1000, 1001, 1005, 1001});
  EXPECT_TRUE(cursor.has_route());
  EXPECT_TRUE(cursor.observe_route(1000, 0.5));
  EXPECT_EQ(cursor.cursor().index, 0u);
  EXPECT_FALSE(cursor.observe_route(1000, 0.2));  // falls back within the edge
  EXPECT_TRUE(cursor.observe_route(1000, 0.9));
  EXPECT_TRUE(cursor.observe_route(1005, 0.0));  // skipping an edge is allowed (a missed report)
  EXPECT_EQ(cursor.cursor().index, 2u);
  EXPECT_FALSE(cursor.observe_route(1000, 0.0));  // no way back
  EXPECT_EQ(cursor.cursor().edge_id, 1005);
  EXPECT_TRUE(cursor.observe_route(1001, 0.1));  // the route revisits 1001: the later occurrence
  EXPECT_EQ(cursor.cursor().index, 3u);
}

TEST(RouteCursor, RefusesAnEdgeOffTheRouteAndBadDistances)
{
  RouteCursorTracker cursor;
  cursor.set_route({1000, 1001});
  EXPECT_FALSE(cursor.observe_route(2000, 0.1));
  EXPECT_FALSE(cursor.observe_route(1000, -0.1));
  EXPECT_FALSE(cursor.observe_route(1000, std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(cursor.cursor().on_route);
}

TEST(RunMachine, StartKeepsThePlannedRouteButResetsTheCursor)
{
  RunMachine run;
  run.route().set_route({1000, 1001});
  run.start();
  EXPECT_TRUE(run.route().observe_route(1001, 0.3));
  run.end();
  run.start();
  EXPECT_FALSE(run.route().cursor().on_route);
  EXPECT_TRUE(run.route().has_route());
}
}  // namespace
}  // namespace uamc
