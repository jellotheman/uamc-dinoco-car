#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_mission/bypass.hpp"
#include "uamc_mission/course_context.hpp"
#include "uamc_mission/route_binding.hpp"
#include "uamc_mission/route_bypass.hpp"
#include "uamc_mission/route_steps.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
using uamc_assessment::Coverage;
using uamc_assessment::Footprint;

const std::string kData = UAMC_COURSE_DATA_DIR;
constexpr Footprint CAR{0.300, 0.100, 0.125};
constexpr double MAX_CURVATURE = 2.4;

std::shared_ptr<const uamc_course::CourseSnapshot> practice_course()
{
  return uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"),
    uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml"));
}

// --- The route's alignment ---------------------------------------------------------------------

TEST(RouteAlignment, ACarOnTheRouteSeesItDeadAhead)
{
  const auto lane = route_alignment(0.0, 0.0);
  ASSERT_TRUE(lane);
  EXPECT_DOUBLE_EQ(lane->center_y_m, 0.0);
  EXPECT_DOUBLE_EQ(lane->yaw_rad, 0.0);
}

TEST(RouteAlignment, ACarLeftOfTheRouteSeesItToItsRightAndAHeadingErrorTurnsIt)
{
  const auto left = route_alignment(0.02, 0.0);
  ASSERT_TRUE(left);
  EXPECT_NEAR(left->center_y_m, -0.02, 1e-12);
  const auto turned = route_alignment(0.0, 0.05);
  ASSERT_TRUE(turned);
  EXPECT_NEAR(turned->yaw_rad, -0.05, 1e-12);
  // The route's line crosses the axle's x = 0 at -d / cos(e) to the car's left.
  const auto both = route_alignment(0.02, 0.05);
  ASSERT_TRUE(both);
  EXPECT_NEAR(both->center_y_m, -0.02 / std::cos(0.05), 1e-12);
}

TEST(RouteAlignment, ABackwardOrNonFiniteHeadingHasNone)
{
  EXPECT_FALSE(route_alignment(0.0, 1.9));
  EXPECT_FALSE(route_alignment(0.0, std::nan("")));
  EXPECT_FALSE(route_alignment(std::nan(""), 0.0));
}

TEST(RouteAlignment, TheBypassBuildsFromARouteAlignmentWithinTheDepartureTolerance)
{
  EXPECT_TRUE(BypassReference::make(*route_alignment(0.02, 0.03), MAX_CURVATURE));
  EXPECT_FALSE(BypassReference::make(*route_alignment(0.08, 0.0), MAX_CURVATURE));
}

// --- The keep-out rule: never into the bus lane ------------------------------------------------

BypassReference reference_to(BypassSide side)
{
  BypassGeometry geometry;
  geometry.side = side;
  return *BypassReference::make({0.0, 0.0}, MAX_CURVATURE, geometry);
}

TEST(BypassKeepOut, ABypassToTheSideOfABusLaneHoldsInsteadAndOneToTheOtherSideDoesNot)
{
  const auto right = reference_to(BypassSide::Right);
  const auto left = reference_to(BypassSide::Left);
  // The car stands in the course frame facing +x; its right is -y.
  const CoursePose car{3.0, 2.0, 0.0};
  const KeepOutPolygon lane{{3.5, 1.70}, {4.5, 1.70}, {4.5, 1.86}, {3.5, 1.86}};
  EXPECT_TRUE(bypass_enters(right.path(), CAR, car, {lane}));
  EXPECT_FALSE(bypass_enters(left.path(), CAR, car, {lane}));
  EXPECT_FALSE(bypass_enters(right.path(), CAR, car, {}));
}

TEST(BypassKeepOut, TheCarsHeadingTurnsThePathIntoTheCourseFrame)
{
  const auto right = reference_to(BypassSide::Right);
  // Facing -x (west) the car's right is +y: the same lane drawn to the north is entered, to the south not.
  const CoursePose car{3.0, 2.0, 3.14159265358979323846};
  const KeepOutPolygon north{{1.5, 2.14}, {2.5, 2.14}, {2.5, 2.30}, {1.5, 2.30}};
  const KeepOutPolygon south{{1.5, 1.70}, {2.5, 1.70}, {2.5, 1.86}, {1.5, 1.86}};
  EXPECT_TRUE(bypass_enters(right.path(), CAR, car, {north}));
  EXPECT_FALSE(bypass_enters(right.path(), CAR, car, {south}));
}

TEST(BypassKeepOut, AZoneJustBehindOrBeyondTheBypassIsNotEntered)
{
  const auto right = reference_to(BypassSide::Right);
  const CoursePose car{0.0, 0.0, 0.0};
  const KeepOutPolygon behind{{-3.0, -0.3}, {-1.0, -0.3}, {-1.0, 0.3}, {-3.0, 0.3}};
  const KeepOutPolygon beyond{{4.0, -0.3}, {5.0, -0.3}, {5.0, 0.3}, {4.0, 0.3}};
  EXPECT_FALSE(bypass_enters(right.path(), CAR, car, {behind, beyond}));
}

TEST(BypassKeepOut, ThePracticeOverlaysKeepOutHoldsTheBusLaneAndTheCrosswalks)
{
  const auto course = practice_course();
  const auto keep_out = bypass_keep_out(*course);
  const auto has = [&](double x0, double y0, double x1, double y1) {
      return std::any_of(keep_out.begin(), keep_out.end(), [&](const KeepOutPolygon & polygon) {
          return std::all_of(polygon.begin(), polygon.end(), [&](const auto & point) {
              return point[0] >= x0 - 1e-6 && point[0] <= x1 + 1e-6 && point[1] >= y0 - 1e-6 &&
                     point[1] <= y1 + 1e-6;
            }) && polygon.size() == 4U;
        });
    };
  // The red bus lane of the drawing (Track.svg), x 6.807 to 15.085, y 3.451 to 3.799.
  EXPECT_TRUE(has(6.807, 3.451, 15.085, 3.799));
  // 3 crosswalk zones and 4 ring / junction areas at least.
  EXPECT_GE(keep_out.size(), 6U);
}

TEST(BypassKeepOut, TheBottomRoadBypassStaysOffTheKeepOutZones)
{
  // The straight stretch the Intermediate run bypasses on: westbound along y 0.93 from x 14.8.
  const auto course = practice_course();
  const auto keep_out = bypass_keep_out(*course);
  const auto right = reference_to(BypassSide::Right);
  EXPECT_FALSE(bypass_enters(right.path(), CAR, {14.80, 0.93, 3.14159265358979323846}, keep_out));
}

// --- The stretches ------------------------------------------------------------------------------

TEST(BypassStretches, TheIntermediateRouteHasTheBottomRoadStretchAfterTheLastCrosswalkButBeforeTheBay)
{
  const auto course = practice_course();
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{});
  const auto stretches = bypass_stretches(*course, *path);
  ASSERT_EQ(stretches.size(), 1U);
  EXPECT_EQ(stretches[0].zone_id, "z_bypass_bottom_road");
  // Long enough for the 2.55 m bypass and its margin, and over before the parking inspection at ~27.9 m.
  EXPECT_GT(stretches[0].end_s_m - stretches[0].begin_s_m, 3.2);
  EXPECT_LT(stretches[0].end_s_m, 27.88);
}

// --- Basic knows no pose on the course ----------------------------------------------------------

TEST(CourseContext, OnlyACourseWithABusLaneForbidsBasicsBypass)
{
  EXPECT_FALSE(CourseContext().has_bus_lane());
  EXPECT_TRUE(CourseContext(practice_course()).has_bus_lane());
}

// --- The handler --------------------------------------------------------------------------------

constexpr std::int64_t kNow = 5'000'000'000;
const BypassStretch kStretch{"z_stretch", 10.0, 20.0};

TaskDecision travel()
{
  return {TaskState::Travel, 0.1, std::nullopt, false, std::nullopt};
}

HandlerInput at(double s, std::int64_t hold_started = kNow)
{
  HandlerInput input;
  input.now_ns = kNow + 100'000'000;
  input.hold_started_ns = hold_started;
  RouteCursor cursor;
  cursor.route_s_m = s;
  cursor.status = 2;
  input.route = cursor;
  input.along_track_m = s;
  return input;
}

RouteEvidence seen(double contact)
{
  RouteEvidence evidence;
  evidence.scan_current = true;
  evidence.obstacle_contact_m = contact;
  return evidence;
}

RouteEvidence clear_bypass(double contact, double length = 2.57)
{
  auto evidence = seen(contact);
  evidence.bypass = Coverage::Clear;
  evidence.bypass_stamp_ns = kNow + 10'000'000;
  evidence.bypass_length_m = length;
  evidence.bypass_steering_rad = -0.1;
  return evidence;
}

TEST(RouteBypassHandler, CruisesUpToTheStretchAndThroughOneWithNothingOnIt)
{
  RouteBypassHandler handler(kStretch, {});
  auto proposal = handler.propose(at(5.0), RouteEvidence{});
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(proposal.speed_cap_mps, 0.16);
  EXPECT_FALSE(proposal.owns_path);
  proposal = handler.propose(at(12.0), seen(std::nan("")));
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_FALSE(handler.done());
  EXPECT_FALSE(handler.propose(at(20.1), RouteEvidence{}).owns_path);
  EXPECT_TRUE(handler.done());
}

TEST(RouteBypassHandler, WaitsOnTheStretchForAScanAndForTheRoutePosition)
{
  RouteBypassHandler handler(kStretch, {});
  EXPECT_EQ(handler.propose(at(12.0), RouteEvidence{}).hold, HoldDirective::Wait);
  auto lost = at(12.0);
  lost.route.reset();
  EXPECT_EQ(handler.propose(lost, seen(2.0)).hold, HoldDirective::Wait);
}

TEST(RouteBypassHandler, ApproachesAnObstructionSlowlyAndHoldsShortOfIt)
{
  RouteBypassHandler handler(kStretch, {});
  const auto far = handler.propose(at(12.0), seen(0.6));
  EXPECT_EQ(far.hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_LT(*far.speed_cap_mps, 0.16);
  EXPECT_GE(*far.speed_cap_mps, 0.045);
  EXPECT_EQ(handler.phase(), RouteBypassPhase::Watch);
  const auto near = handler.propose(at(12.5), seen(0.45));
  EXPECT_EQ(near.hold, HoldDirective::Wait);
  EXPECT_FALSE(near.owns_path);
  EXPECT_EQ(handler.phase(), RouteBypassPhase::Wait);
  EXPECT_STREQ(near.narrative.activity, "wait_bypass");
}

TEST(RouteBypassHandler, GoesOnlyOnABypassObservedClearSinceTheHoldBegan)
{
  RouteBypassHandler handler(kStretch, {});
  handler.propose(at(12.5), seen(0.5));
  // Unknown, or occupied, or checked before the hold began: still waiting.
  auto unknown = seen(0.5);
  EXPECT_EQ(handler.propose(at(12.5), unknown).hold, HoldDirective::Wait);
  auto occupied = clear_bypass(0.5);
  occupied.bypass = Coverage::Occupied;
  const auto blocked = handler.propose(at(12.5), occupied);
  EXPECT_EQ(blocked.hold, HoldDirective::Wait);
  EXPECT_FALSE(blocked.owns_path);
  EXPECT_STREQ(blocked.narrative.reason, "Bypass departure or return is occupied");
  auto stale = clear_bypass(0.5);
  stale.bypass_stamp_ns = kNow - 1;
  EXPECT_FALSE(handler.propose(at(12.5), stale).owns_path);
  // Observed clear after the hold: it takes the path with the bypass steering.
  const auto go = handler.propose(at(12.5), clear_bypass(0.5));
  EXPECT_TRUE(go.owns_path);
  EXPECT_EQ(go.steering_rad, -0.1);
  EXPECT_EQ(go.hold, HoldDirective::ReleaseWhenStopped);
}

TEST(RouteBypassHandler, HoldsWhenTheBypassWouldEnterTheBusLaneEvenIfTheScanIsClear)
{
  RouteBypassHandler handler(kStretch, {});
  handler.propose(at(12.5), seen(0.5));
  auto evidence = clear_bypass(0.5);
  evidence.bypass_refusal = "Bypass would enter the bus lane, a crosswalk or a junction";
  for (int i = 0; i < 3; ++i) {
    const auto proposal = handler.propose(at(12.5), evidence);
    EXPECT_EQ(proposal.hold, HoldDirective::Wait);
    EXPECT_FALSE(proposal.owns_path);
    EXPECT_STREQ(proposal.narrative.reason, "Bypass would enter the bus lane, a crosswalk or a junction");
  }
  EXPECT_EQ(handler.phase(), RouteBypassPhase::Wait);
}

TEST(RouteBypassHandler, HoldsWhenTheStretchEndsBeforeTheBypassWould)
{
  RouteBypassHandler handler(kStretch, {});
  handler.propose(at(17.5), seen(0.5));
  // 17.5 + 2.57 + 0.10 > 20.
  const auto proposal = handler.propose(at(17.5), clear_bypass(0.5));
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_FALSE(proposal.owns_path);
  EXPECT_STREQ(proposal.narrative.reason, "The bypass would leave the straight stretch");
}

TEST(RouteBypassHandler, DrivesTheBypassThenVerifiesItIsBackOnTheRoute)
{
  RouteBypassHandler handler(kStretch, {});
  handler.propose(at(12.5), seen(0.5));
  auto evidence = clear_bypass(0.5);
  const auto go = handler.propose(at(12.5), evidence);
  ASSERT_TRUE(go.owns_path);
  // The hold engine released: the handler takes the departure.
  const auto settlement = handler.settle(at(12.5), evidence, travel());
  ASSERT_TRUE(settlement.narrative);
  EXPECT_STREQ(settlement.narrative->activity, "bypass");
  EXPECT_EQ(handler.phase(), RouteBypassPhase::Bypass);
  EXPECT_DOUBLE_EQ(handler.departure_s_m(), 12.5);
  // Mid-bypass: the bypass owns the path; losing its steering is a fault.
  auto mid = clear_bypass(0.5);
  const auto drive = handler.propose(at(13.5), mid);
  EXPECT_TRUE(drive.owns_path);
  EXPECT_EQ(*drive.speed_cap_mps, 0.10);
  mid.bypass_steering_rad.reset();
  EXPECT_NE(handler.propose(at(13.6), mid).fault, nullptr);
}

TEST(RouteBypassHandler, ItsDoneOnlyOnceTheCarIsAlignedAndFaultsIfItIsNotBackInTime)
{
  const auto departed = [] {
      auto handler = std::make_unique<RouteBypassHandler>(kStretch, RouteBypassConfig{});
      handler->propose(at(12.5), seen(0.5));
      auto evidence = clear_bypass(0.5);
      handler->propose(at(12.5), evidence);
      handler->settle(at(12.5), evidence, travel());
      return handler;
    };
  auto handler = departed();
  RouteEvidence end;
  end.scan_current = true;
  // At the end of the bypass, not yet aligned: it checks, slowly, and waits for the alignment.
  auto proposal = handler->propose(at(15.1), end);
  EXPECT_EQ(handler->phase(), RouteBypassPhase::Verify);
  EXPECT_EQ(*proposal.speed_cap_mps, 0.06);
  EXPECT_FALSE(handler->done());
  end.route_aligned = true;
  handler->propose(at(15.15), end);
  EXPECT_TRUE(handler->done());

  auto late = departed();
  RouteEvidence off;
  late->propose(at(15.1), off);
  // Still off the line and still on the stretch: it keeps tracking the line (it owns the path).
  off.bypass_steering_rad = 0.05;
  const auto tracking = late->propose(at(16.0), off);
  EXPECT_EQ(tracking.fault, nullptr);
  EXPECT_TRUE(tracking.owns_path);
  EXPECT_EQ(tracking.steering_rad, 0.05);
  // The stretch ends before it is back: a failed return holds.
  EXPECT_NE(late->propose(at(20.1), off).fault, nullptr);
}

TEST(RouteBypassHandler, AnObstructionThatLeavesWhileTheCarHoldsIsWatchedForAgain)
{
  RouteBypassHandler handler(kStretch, {});
  handler.propose(at(12.5), seen(0.5));
  EXPECT_EQ(handler.phase(), RouteBypassPhase::Wait);
  RouteEvidence gone;
  gone.scan_current = true;
  const auto proposal = handler.propose(at(12.5), gone);
  EXPECT_EQ(handler.phase(), RouteBypassPhase::Watch);
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
}

TEST(RouteAlignmentSettle, TheCarIsBackOnlyOnceItsOffsetAndHeadingStayWithinToleranceForTheWholePersistence)
{
  constexpr std::int64_t MS = 1000000;
  RouteAlignmentSettle settle{0.03, 0.04, 500 * MS};
  // A single tick within tolerance is not settled (a heading swinging through zero passes it once).
  EXPECT_FALSE(settle.update(0, 0.01, 0.0));
  EXPECT_FALSE(settle.update(250 * MS, 0.01, 0.02));
  // A tick out of tolerance (heading, then offset) restarts the persistence.
  EXPECT_FALSE(settle.update(300 * MS, 0.01, 0.05));
  EXPECT_FALSE(settle.update(400 * MS, 0.01, 0.0));
  EXPECT_FALSE(settle.update(600 * MS, 0.04, 0.0));
  EXPECT_FALSE(settle.update(700 * MS, -0.02, -0.03));
  EXPECT_FALSE(settle.update(1100 * MS, 0.0, 0.01));
  EXPECT_TRUE(settle.update(1200 * MS, 0.0, -0.01));
  settle.reset();
  EXPECT_FALSE(settle.update(1300 * MS, 0.0, 0.0));
}
// --- A crossing inside a stretch (S-17) ---------------------------------------------------------

namespace kinds = uamc::task::handler_kind;

TEST(RouteBypassGuard, ACrosswalkInsideAStretchIsRefused)
{
  const std::vector<BypassStretch> stretches{{"z_stretch", 4.0, 6.0}};
  try {
    refuse_crossings_in_bypass({{kinds::Crosswalk, 0, 5.0}}, stretches);
    FAIL() << "not refused";
  } catch (const std::invalid_argument & e) {
    const std::string message = e.what();
    EXPECT_NE(message.find("z_stretch"), std::string::npos) << message;
    EXPECT_NE(message.find("5.00"), std::string::npos) << message;
  }
}

TEST(RouteBypassGuard, AStopLineWhoseHoldPointIsInsideAStretchIsRefused)
{
  RouteStep stop{kinds::StopLine, 0, 6.5};
  stop.hold_s_m = 5.9;
  EXPECT_THROW(refuse_crossings_in_bypass({stop}, {{"z_stretch", 4.0, 6.0}}), std::invalid_argument);
}

TEST(RouteBypassGuard, FeaturesOutsideEveryStretchAndTheManeuversThemselvesPass)
{
  const std::vector<BypassStretch> stretches{{"z_bypass_bottom_road", 23.65, 27.45}};
  EXPECT_NO_THROW(refuse_crossings_in_bypass({{kinds::StopLine, 1, 23.13}, {kinds::Bypass, 0, 23.65},
    {kinds::Parking, 0, 27.0}, {kinds::Crosswalk, 2, 30.47}}, stretches));
}

TEST(RouteBypassGuard, TheIntermediateRouteHasNoCrossingInItsStretch)
{
  const auto course = practice_course();
  std::vector<uamc_course::EdgeId> edges;
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{0.411, 0.05}, &edges);
  auto signals = signal_routes(*course, *path, edges);
  auto rings = roundabout_routes(*course, *path, edges);
  auto crosswalks = crosswalk_routes(*course, *path);
  auto stops = stop_line_routes(*course, *path);
  const auto built = feature_steps(signals, rings, crosswalks, stops, crosswalk_spans(*course, *path), 0.77);
  const auto stretches = bypass_stretches(*course, *path);
  ASSERT_EQ(stretches.size(), 1U);
  EXPECT_NO_THROW(refuse_crossings_in_bypass(built.steps, stretches));
}

TEST(LaneObstacle, AnObstacleWithinTheHoldDistanceOutsideEveryStretchHoldsWithAReason)
{
  const auto hold = lane_obstacle_hold({kStretch}, 5.0, 0.45, 0.5);
  ASSERT_TRUE(hold);
  EXPECT_EQ(hold->hold, HoldDirective::Wait);
  EXPECT_EQ(hold->kind, HandlerKind::Constraint);
  EXPECT_FALSE(hold->owns_path);
  EXPECT_EQ(hold->handler, "lane_obstacle");
  EXPECT_STREQ(hold->narrative.activity, "waiting_obstacle");
  EXPECT_STREQ(hold->narrative.reason, "Obstacle in the lane outside a bypass stretch");
  EXPECT_TRUE(lane_obstacle_hold({kStretch}, 21.0, 0.2, 0.5));
}

TEST(LaneObstacle, InsideAStretchTheBypassOwnsItAndAFarOrNoObstacleIsNothing)
{
  EXPECT_FALSE(lane_obstacle_hold({kStretch}, 12.0, 0.3, 0.5));
  EXPECT_FALSE(lane_obstacle_hold({kStretch}, 10.0, 0.3, 0.5));
  EXPECT_FALSE(lane_obstacle_hold({kStretch}, 5.0, 0.6, 0.5));
  EXPECT_FALSE(lane_obstacle_hold({kStretch}, 5.0, std::nullopt, 0.5));
  EXPECT_FALSE(lane_obstacle_hold({}, 5.0, std::nan(""), 0.5));
}
}  // namespace
}  // namespace uamc
