#include <gtest/gtest.h>

#include <cmath>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/parking_handler.hpp"
#include "uamc_mission/task_runner.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
using uamc_assessment::Coverage;
constexpr double kPi = 3.14159265358979323846;
constexpr std::int64_t kNow = 20'000'000'000;
constexpr std::int64_t kTimeout = 350'000'000;
const BayFrame kBay{{10.19, 0.546, kPi}, 0.765, 0.35};

ParkingConfig config()
{
  ParkingConfig result;
  result.footprint = {0.30, 0.10, 0.125};
  result.cruise_mps = 0.16;
  result.reverse_mps = 0.10;
  result.tuning.radius_m = 0.45;  // the start poses below are laid out for this radius
  result.tuning.tail_m = 0.10;
  result.evidence_timeout_ns = kTimeout;
  result.standstill_dwell_ns = 450'000'000;
  result.standstill_speed_mps = 0.015;
  return result;
}

// The bay as the route sees it: the car's rear axle at route position s is (11.58 - s, 0.9).
ParkingRoute route()
{
  ParkingRoute result;
  result.bay_id = "bay_s2";
  result.bay = kBay;
  result.inspect_s_m = 0.5;
  result.start_s_m = 2.0;
  return result;
}

HandlerInput at(double along, std::optional<std::int64_t> hold = std::nullopt,
  std::int64_t now = kNow)
{
  return HandlerInput{now, hold, RouteCursor{0, along, along, 2}, along};
}

RouteEvidence bay(Coverage state, std::int64_t stamp = kNow)
{
  RouteEvidence evidence;
  evidence.bay = state;
  evidence.bay_stamp_ns = stamp;
  return evidence;
}

AxlePose on_road(double u, double h = 0.0)
{
  // Bay frame u (west here) and the road 0.354 m north of the bay's centre line.
  return {kBay.centre.x - u, kBay.centre.y + 0.354, kBay.centre.yaw + h};
}

// A car on the road at the maneuver's start, stopped, with the bay known in the same frame.
RouteEvidence stopped(const AxlePose & car, Coverage state = Coverage::Clear)
{
  auto evidence = bay(state);
  evidence.car = car;
  evidence.bay_centre = kBay.centre;
  evidence.speed_mps = 0.0;
  return evidence;
}

// Drive a handler to the point where it plans: bay seen free, car at the stopping place, hold
// long enough.
ParkingHandler planned(ParkingHandler handler = ParkingHandler(route(), config()))
{
  handler.propose(at(0.2), bay(Coverage::Clear));
  handler.propose(at(1.95), bay(Coverage::Unknown));
  handler.propose(at(2.0, kNow - 600'000'000), stopped(on_road(0.75)));
  return handler;
}
}  // namespace

TEST(ParkingHandler, AFreshFreeBayLetsTheCarDriveOnAtCruise)
{
  ParkingHandler handler(route(), config());
  const auto proposal = handler.propose(at(0.2), bay(Coverage::Clear));
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  ASSERT_TRUE(proposal.speed_cap_mps);
  EXPECT_DOUBLE_EQ(*proposal.speed_cap_mps, 0.16);
  EXPECT_FALSE(proposal.owns_path);
  EXPECT_FALSE(proposal.reverse);
  EXPECT_STREQ(proposal.narrative.activity, "approach_bay");
  EXPECT_FALSE(handler.done());
}

TEST(ParkingHandler, AnOccupiedBayRefusesAtOnceWithItsReason)
{
  ParkingHandler handler(route(), config());
  const auto proposal = handler.propose(at(0.0), bay(Coverage::Occupied));
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.narrative.activity, "refused_bay");
  EXPECT_STREQ(proposal.narrative.reason, "Bay occupied: not entering");
}

TEST(ParkingHandler, AnUncertainBayHoldsBeforeTheInspectionPointAndNotBefore)
{
  // Unknown (also what a stale, partly seen or never seen bay arrives as), far from the point.
  EXPECT_EQ(ParkingHandler(route(), config()).propose(at(0.0), bay(Coverage::Unknown)).hold,
    HoldDirective::ReleaseWhenStopped);
  for (const auto evidence : {bay(Coverage::Unknown), bay(Coverage::Clear, 0),
      bay(Coverage::Clear, kNow - kTimeout - 1), bay(Coverage::Clear, kNow + 1)})
  {
    ParkingHandler handler(route(), config());
    const auto proposal = handler.propose(at(0.43), evidence);
    EXPECT_EQ(proposal.hold, HoldDirective::Wait);
    EXPECT_STREQ(proposal.narrative.activity, "refused_bay");
    EXPECT_STREQ(proposal.narrative.reason, "Bay not seen free: not entering");
  }
  // At the edge of the timeout the observation still counts.
  ParkingHandler fresh(route(), config());
  EXPECT_EQ(fresh.propose(at(0.42), bay(Coverage::Clear, kNow - kTimeout)).hold,
    HoldDirective::ReleaseWhenStopped);
}

TEST(ParkingHandler, ABayOccupiedAfterItWasSeenFreeStillRefusesBeforeTheCarCommits)
{
  ParkingHandler handler(route(), config());
  handler.propose(at(0.2), bay(Coverage::Clear));
  EXPECT_EQ(handler.propose(at(0.3), bay(Coverage::Occupied)).hold, HoldDirective::Wait);
}

TEST(ParkingHandler, ABayOccupiedWhileTheCarWaitsAtTheStartIsNotPlannedFor)
{
  ParkingHandler handler(route(), config());
  handler.propose(at(0.2), bay(Coverage::Clear));
  const auto proposal = handler.propose(at(2.0, kNow - 600'000'000),
    stopped(on_road(0.75), Coverage::Occupied));
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_FALSE(proposal.owns_path);
  EXPECT_STREQ(proposal.narrative.activity, "refused_bay");
  EXPECT_NE(handler.phase(), ParkingPhase::Reversing);
}

TEST(ParkingHandler, ABaySeenFreeIsRememberedOnceTheCarMovesOnPastIt)
{
  ParkingHandler handler(route(), config());
  handler.propose(at(0.2), bay(Coverage::Clear));
  // Beyond the inspection point the bay is no longer in view: that is no reason to hold.
  const auto proposal = handler.propose(at(0.9), bay(Coverage::Unknown));
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  ASSERT_TRUE(proposal.speed_cap_mps);
}

TEST(ParkingHandler, WaitsForALocalisedRoute)
{
  ParkingHandler handler(route(), config());
  HandlerInput input{kNow, std::nullopt, std::nullopt, 0.2};
  const auto proposal = handler.propose(input, bay(Coverage::Clear));
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.narrative.activity, "waiting_route");
}

TEST(ParkingHandler, StopsAtTheManeuverStartAndWaitsForAMeasuredStandstill)
{
  ParkingHandler handler(route(), config());
  handler.propose(at(0.2), bay(Coverage::Clear));
  const auto stopping = handler.propose(at(1.93), stopped(on_road(0.75)));
  EXPECT_EQ(stopping.hold, HoldDirective::Wait);
  EXPECT_STREQ(stopping.narrative.activity, "positioning");
  EXPECT_FALSE(stopping.owns_path);
  // Held for less than the dwell: not planned yet.
  auto short_hold = handler.propose(at(2.0, kNow - 300'000'000), stopped(on_road(0.75)));
  EXPECT_FALSE(short_hold.owns_path);
  // Held long enough but still rolling.
  auto moving = stopped(on_road(0.75));
  moving.speed_mps = 0.05;
  EXPECT_FALSE(handler.propose(at(2.0, kNow - 600'000'000), moving).owns_path);
  // No pose at all.
  auto blind = stopped(on_road(0.75));
  blind.car.reset();
  EXPECT_FALSE(handler.propose(at(2.0, kNow - 600'000'000), blind).owns_path);
  EXPECT_EQ(handler.phase(), ParkingPhase::Positioning);
}

TEST(ParkingHandler, ReversesAlongAPlanOnceStoppedAndOwnsThePath)
{
  auto handler = planned();
  EXPECT_EQ(handler.phase(), ParkingPhase::Reversing);
  const auto proposal = handler.propose(at(2.0, kNow - 600'000'000), stopped(on_road(0.75)));
  EXPECT_TRUE(proposal.owns_path);
  EXPECT_TRUE(proposal.reverse);
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  ASSERT_TRUE(proposal.speed_cap_mps);
  EXPECT_DOUBLE_EQ(*proposal.speed_cap_mps, 0.10);
  EXPECT_EQ(proposal.kind, HandlerKind::Maneuver);
  EXPECT_STREQ(proposal.narrative.activity, "reversing_into_bay");
  ASSERT_TRUE(handler.reverse_reference(on_road(0.75)));
  EXPECT_GT(handler.reverse_reference(on_road(0.75))->points.size(), 20u);
}

TEST(ParkingHandler, ACarThatCannotBePlannedFromFaultsWithAReason)
{
  ParkingHandler handler(route(), config());
  handler.propose(at(0.2), bay(Coverage::Clear));
  handler.propose(at(1.95), bay(Coverage::Unknown));
  // Stopped well short of the place the arcs need.
  const auto proposal = handler.propose(at(2.0, kNow - 600'000'000), stopped(on_road(0.3)));
  ASSERT_NE(proposal.fault, nullptr);
  EXPECT_NE(std::string(proposal.fault).find("Cannot plan"), std::string::npos);
}

TEST(ParkingHandler, TheFinishCriteriaAreTheTaskDefinitions)
{
  const ParkingConfig defaults;
  const auto & finish = uamc::task::find_task("parking")->finish;
  EXPECT_DOUBLE_EQ(defaults.finish_clearance_m, finish.bay_min_clearance_m);
  EXPECT_DOUBLE_EQ(defaults.finish_heading_rad, finish.bay_max_heading_rad);
}

TEST(ParkingHandler, FinishesWhenParkedInsideTheMarks)
{
  auto handler = planned();
  const auto goal = parked_axle(kBay, config().footprint);
  // At the end of the plan the car is told to stop where it is, to finish.
  auto proposal = handler.propose(at(2.0, kNow - 600'000'000), stopped(goal));
  EXPECT_EQ(proposal.hold, HoldDirective::FinishWhenStopped);
  EXPECT_STREQ(proposal.narrative.activity, "parked");
  EXPECT_FALSE(proposal.owns_path);
  // 1.5 cm across and 4 degrees off are inside the criteria with room to spare for the car's own
  // pose error (see `aim_clearance_margin_m`).
  auto handler2 = planned();
  proposal = handler2.propose(at(2.0, kNow - 600'000'000),
      stopped(AxlePose{goal.x, goal.y + 0.015, goal.yaw}));
  EXPECT_EQ(proposal.hold, HoldDirective::FinishWhenStopped);
  auto handler3 = planned();
  proposal = handler3.propose(at(2.0, kNow - 600'000'000),
      stopped(AxlePose{goal.x, goal.y, goal.yaw + 4.0 * kPi / 180.0}));
  EXPECT_EQ(proposal.hold, HoldDirective::FinishWhenStopped);
}

namespace
{
// The bay pose in the bay's frame (u along the parked heading, v to its left).
AxlePose in_bay(double u, double v, double h)
{
  return {kBay.centre.x + std::cos(kBay.centre.yaw) * u - std::sin(kBay.centre.yaw) * v,
    kBay.centre.y + std::sin(kBay.centre.yaw) * u + std::cos(kBay.centre.yaw) * v,
    kBay.centre.yaw + h};
}

// Where the move the handler gives the tracker ends, as the car's world pose (the reference is
// mirrored in x when the move is backward) with the car's own heading `yaw` left unchanged.
AxlePose end_of_move(const ParkingHandler & handler, const AxlePose & car, bool backward)
{
  const auto last = handler.reverse_reference(car)->points.back();
  const double x = backward ? -last.x : last.x;
  const double c = std::cos(car.yaw);
  const double s = std::sin(car.yaw);
  return {car.x + c * x - s * last.y, car.y + s * x + c * last.y, car.yaw};
}

constexpr auto kHeld = kNow - 600'000'000;
constexpr double kParkedU = -0.10;
constexpr double kNineDegrees = 9.0 * kPi / 180.0;
}  // namespace

TEST(ParkingHandler, AParkedPoseOutsideTheCriteriaWaitsForStandstillAndThenCorrects)
{
  auto handler = planned();
  const auto crooked = in_bay(kParkedU, 0.0, kNineDegrees);
  // Rolling: hold, do not plan.
  auto rolling = stopped(crooked);
  rolling.speed_mps = 0.05;
  auto proposal = handler.propose(at(2.0, kHeld), rolling);
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_FALSE(proposal.owns_path);
  EXPECT_EQ(proposal.fault, nullptr);
  EXPECT_EQ(handler.phase(), ParkingPhase::Settling);
  // Held a short time only: still not.
  EXPECT_FALSE(handler.propose(at(2.0, kNow - 100'000'000), stopped(crooked)).owns_path);
  EXPECT_EQ(handler.corrections(), 0);
  // Stopped: one short move that owns the path.
  proposal = handler.propose(at(2.0, kHeld), stopped(crooked));
  EXPECT_EQ(handler.phase(), ParkingPhase::Correcting);
  EXPECT_EQ(handler.corrections(), 1);
  EXPECT_TRUE(proposal.owns_path);
  EXPECT_EQ(proposal.hold, HoldDirective::ReleaseWhenStopped);
  ASSERT_TRUE(proposal.speed_cap_mps);
  EXPECT_DOUBLE_EQ(*proposal.speed_cap_mps, 0.10);
  EXPECT_STREQ(proposal.narrative.activity, "correcting_in_bay");
  const auto reference = handler.reverse_reference(crooked);
  ASSERT_TRUE(reference);
  EXPECT_GT(reference->points.size(), 3u);
  EXPECT_LT(reference->remaining_m, 0.35);
}

TEST(ParkingHandler, APoseInsideTheCriteriaIsFinishedWithoutACorrection)
{
  auto handler = planned();
  const auto proposal = handler.propose(at(2.0, kHeld), stopped(in_bay(kParkedU, 0.01, 0.03)));
  EXPECT_EQ(proposal.hold, HoldDirective::FinishWhenStopped);
  EXPECT_EQ(handler.corrections(), 0);
}

TEST(ParkingHandler, TheCorrectionIsPlannedInTheBayFrameWhereverTheBayStands)
{
  // The same stop with the whole scene moved 3 m: the move the tracker is given is the same.
  const auto points = [](double dx) {
      ParkingHandler handler(route(), config());
      handler.propose(at(0.2), bay(Coverage::Clear));
      handler.propose(at(1.95), bay(Coverage::Unknown));
      const auto shift = [dx](RouteEvidence evidence) {
          evidence.car->x += dx;
          evidence.bay_centre->x += dx;
          return evidence;
        };
      handler.propose(at(2.0, kHeld), shift(stopped(on_road(0.75))));
      auto crooked = in_bay(kParkedU, 0.01, kNineDegrees);
      handler.propose(at(2.0, kHeld), shift(stopped(crooked)));
      crooked.x += dx;
      return handler.reverse_reference(crooked)->points;
    };
  const auto here = points(0.0);
  const auto there = points(3.0);
  ASSERT_GT(here.size(), 3u);
  ASSERT_EQ(here.size(), there.size());
  for (std::size_t i = 0; i < here.size(); ++i) {
    EXPECT_NEAR(here[i].x, there[i].x, 1e-9);
    EXPECT_NEAR(here[i].y, there[i].y, 1e-9);
  }
}

TEST(ParkingHandler, ACorrectionThatEndsInsideTheCriteriaFinishesAfterIt)
{
  auto handler = planned();
  auto car = in_bay(kParkedU, 0.0, kNineDegrees);
  auto proposal = handler.propose(at(2.0, kHeld), stopped(car));
  ASSERT_EQ(handler.phase(), ParkingPhase::Correcting);
  auto end = end_of_move(handler, car, proposal.reverse);
  end.yaw = kBay.centre.yaw;
  proposal = handler.propose(at(2.0, kHeld), stopped(end));
  EXPECT_EQ(proposal.hold, HoldDirective::FinishWhenStopped);
  EXPECT_FALSE(proposal.owns_path);
  EXPECT_EQ(handler.phase(), ParkingPhase::Settling);
  EXPECT_EQ(handler.corrections(), 1);
}

TEST(ParkingHandler, APoseInsideTheCriteriaButWithoutRoomForPoseErrorIsCorrectedAndFinishedIfItStays)
{
  // 3 cm across leaves 2 cm to the line: inside the 1 cm criterion, but the car's own pose is
  // good to about 1.5 cm only, so it tries to do better, at most twice, and then finishes.
  auto handler = planned();
  auto car = in_bay(kParkedU, 0.03, 0.0);
  Proposal proposal;
  for (int i = 0; i < 8 && proposal.hold != HoldDirective::FinishWhenStopped; ++i) {
    proposal = handler.propose(at(2.0, kHeld), stopped(car));
    ASSERT_EQ(proposal.fault, nullptr) << i << " " << (proposal.fault ? proposal.fault : "");
    if (handler.phase() == ParkingPhase::Correcting) {
      // The move ends, but the car's own pose says it is still 3 cm across.
      const auto end = end_of_move(handler, car, proposal.reverse);
      car = in_bay((end.x - kBay.centre.x) * std::cos(kBay.centre.yaw) +
          (end.y - kBay.centre.y) * std::sin(kBay.centre.yaw), 0.03, 0.0);
    }
  }
  EXPECT_EQ(proposal.hold, HoldDirective::FinishWhenStopped);
  EXPECT_EQ(handler.corrections(), 2);
}

TEST(ParkingHandler, AtMostTwoCorrectionsThenTheRunFaultsWithTheCriteria)
{
  auto handler = planned();
  // The car is moved to the end of each correction but stays crooked.
  auto car = in_bay(kParkedU, 0.0, kNineDegrees);
  Proposal proposal;
  for (int i = 0; i < 8 && !proposal.fault; ++i) {
    proposal = handler.propose(at(2.0, kHeld), stopped(car));
    if (handler.phase() == ParkingPhase::Correcting) {
      car = end_of_move(handler, car, proposal.reverse);
    }
  }
  EXPECT_EQ(handler.corrections(), 2);
  ASSERT_NE(proposal.fault, nullptr);
  EXPECT_NE(std::string(proposal.fault).find("criteria"), std::string::npos);
}

TEST(ParkingHandler, ACorrectionThatLeavesItsPathFaults)
{
  auto handler = planned();
  const auto car = in_bay(kParkedU, 0.0, kNineDegrees);
  handler.propose(at(2.0, kHeld), stopped(car));
  ASSERT_EQ(handler.phase(), ParkingPhase::Correcting);
  const auto proposal = handler.propose(at(2.0, kHeld), stopped(in_bay(kParkedU, 0.30, 0.0)));
  ASSERT_NE(proposal.fault, nullptr);
  EXPECT_NE(std::string(proposal.fault).find("path"), std::string::npos);
}

TEST(ParkingHandler, AFarAwayCarLeavesThePlanAndFaults)
{
  auto handler = planned();
  const auto lost = stopped(AxlePose{kBay.centre.x - 1.0, kBay.centre.y + 0.9, kBay.centre.yaw});
  const auto proposal = handler.propose(at(2.0, kNow - 600'000'000), lost);
  ASSERT_NE(proposal.fault, nullptr);
  EXPECT_NE(std::string(proposal.fault).find("path"), std::string::npos);
}

TEST(ParkingHandler, NeverReportsDoneSoTheRunnerKeepsItToTheFinish)
{
  auto handler = planned();
  const auto goal = parked_axle(kBay, config().footprint);
  handler.propose(at(2.0, kNow - 600'000'000), stopped(goal));
  EXPECT_FALSE(handler.done());
}

TEST(ParkingRoute, PlacesTheInspectionAndTheStartAlongTheRouteFromTheOverlayBay)
{
  const std::string data = UAMC_COURSE_DATA_DIR;
  auto overlay = uamc_course::load_overlay_file(data + "/practice_intermediate_section_overlay.yaml");
  const auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(data + "/Competition_track_graph.graphml"), overlay);
  std::vector<uamc_course::EdgeId> edges;
  const auto path = uamc_course::plan_route_reference(
    *course, "start_bays", {}, "226", uamc_course::ReferenceConfig{}, &edges);
  ASSERT_TRUE(path);
  const ParkingFootprint footprint{0.30, 0.10, 0.125};
  const ParkingTuning tuning;
  const auto route = parking_route(*course, *path, "bay_s2", footprint, tuning);
  ASSERT_TRUE(route);
  EXPECT_EQ(route->bay_id, "bay_s2");
  EXPECT_NEAR(route->bay.centre.x, 10.19, 1e-9);
  EXPECT_NEAR(route->bay.length_m, 0.765, 1e-9);
  // The route starts at x 11.58 and runs west, so the bay centre (x 10.19) is 1.39 m along. The
  // arcs (0.60 m radius) need a run of about 0.86 m, then the 0.10 m tail, less the 0.10 m the parked axle stands
  // behind the centre, plus the 0.12 m margin (the car stops about 0.05 m short of its target).
  EXPECT_NEAR(route->start_s_m, 1.39 - 0.10 + 0.86 + 0.10 + 0.12, 0.05);
  // The front reaches the bay's near edge (0.3825 m before its centre) 0.60 m after the stop.
  EXPECT_NEAR(route->inspect_s_m, 1.39 - 0.3825 - 0.30 - 0.60, 0.05);
  EXPECT_LT(route->inspect_s_m, route->start_s_m);
  // A bay the overlay does not have, and a route that does not run along any bay.
  EXPECT_FALSE(parking_route(*course, *path, "bay_x", footprint, tuning));
  std::vector<uamc_course::EdgeId> other;
  const auto junction_path = uamc_course::plan_route_reference(
    *course, "start_route", {"56"}, "330", uamc_course::ReferenceConfig{}, &other);
  EXPECT_FALSE(parking_route(*course, *junction_path, "bay_s2", footprint, tuning));
}

TEST(ParkingRoute, OnTheIntermediateRouteTheCarStopsToReverseShortOfTheCrosswalkBeyondTheBays)
{
  // T12: the Intermediate route runs on past the bays and ends inside cw_bottom_road. The run
  // finishes parked, so that crosswalk is never yielded to: the forward stop before reversing must
  // leave the front short of it (cw_bottom_road's near edge is at x 8.60, driving west).
  const std::string data = UAMC_COURSE_DATA_DIR;
  auto overlay = uamc_course::load_overlay_file(data + "/practice_intermediate_section_overlay.yaml");
  const auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(data + "/Competition_track_graph.graphml"), overlay);
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{}, nullptr);
  ASSERT_TRUE(path);
  const ParkingFootprint footprint{0.30, 0.10, 0.125};
  const auto route = parking_route(*course, *path, "bay_s2", footprint, ParkingTuning{});
  ASSERT_TRUE(route);
  const auto crosswalk = path->s_of_edge_offset(1255, 0.32);
  ASSERT_EQ(crosswalk.size(), 1U);
  EXPECT_LT(route->start_s_m + footprint.front_m, crosswalk[0] - 0.15);
}

TEST(ParkingHandler, RearRecheckRequiresFreshAssignedBayAfterMeasuredDwell)
{
  auto tuning = config();
  tuning.route_parking_recheck = true;
  ParkingHandler handler(route(), tuning);
  handler.propose(at(0.2), bay(Coverage::Clear));
  handler.propose(at(2.0), bay(Coverage::Unknown));
  auto evidence = stopped(on_road(0.75));
  const auto hold = kNow + 1;
  const auto tick = [&](std::int64_t offset) {
      evidence.speed_stamp_ns = hold + offset;
      return handler.propose(at(2.0, hold, evidence.speed_stamp_ns), evidence);
    };
  EXPECT_FALSE(tick(20'000'000).owns_path);
  EXPECT_FALSE(tick(200'000'000).owns_path);
  evidence.speed_mps = .05;
  EXPECT_FALSE(tick(220'000'000).owns_path);
  evidence.speed_mps = 0.0;
  EXPECT_FALSE(tick(240'000'000).owns_path);
  evidence.speed_mps.reset();
  EXPECT_FALSE(tick(260'000'000).owns_path);
  evidence.speed_mps = 0.0;
  EXPECT_FALSE(tick(280'000'000).owns_path);
  EXPECT_FALSE(tick(500'000'000).owns_path);
  for (const auto state : {Coverage::Clear, Coverage::Unknown, Coverage::Occupied}) {
    evidence.bay = state;
    evidence.bay_stamp_ns = hold + 720'000'000;
    const auto refused = tick(730'000'000);
    EXPECT_FALSE(refused.owns_path);
    EXPECT_STREQ(refused.narrative.activity, "refused_bay");
  }
  evidence.bay = Coverage::Clear;
  evidence.bay_stamp_ns = hold + 740'000'000;
  const auto reverse = tick(750'000'000);
  EXPECT_TRUE(reverse.owns_path);
  EXPECT_TRUE(reverse.reverse);
}
}  // namespace uamc
