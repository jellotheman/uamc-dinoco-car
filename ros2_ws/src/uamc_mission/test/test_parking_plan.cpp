#include <gtest/gtest.h>

#include <cmath>

#include "uamc_mission/parking_plan.hpp"

namespace uamc
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
// The sim car (profile.yaml) and a practice bay (overlay bay_s2).
const ParkingFootprint kCar{0.30, 0.10, 0.125};
const BayFrame kBay{{10.19, 0.546, kPi}, 0.765, 0.35};
constexpr double kRadius = 0.45;
constexpr double kSpacing = 0.02;

// A point `u` along the bay (the parked heading) and `v` to the left of it.
AxlePose in_bay(const BayFrame & bay, double u, double v, double h)
{
  const double c = std::cos(bay.centre.yaw);
  const double s = std::sin(bay.centre.yaw);
  return {bay.centre.x + c * u - s * v, bay.centre.y + s * u + c * v, bay.centre.yaw + h};
}

// The car on the road: beside the bay's line 0.354 m to the right of its centre, `u` along it.
AxlePose on_road(double u, double h = 0.0) {return in_bay(kBay, u, -0.354, h);}

double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
}  // namespace

TEST(ParkingPlan, ParkedAxleCentresTheFootprintInTheBay)
{
  const auto axle = parked_axle(kBay, kCar);
  // The footprint spans 0.30 ahead of and 0.10 behind the axle, so the axle is 0.10 behind
  // the bay centre along the parked heading (west here).
  EXPECT_NEAR(axle.x, 10.29, 1e-9);
  EXPECT_NEAR(axle.y, 0.546, 1e-9);
  EXPECT_NEAR(wrap(axle.yaw - kPi), 0.0, 1e-9);
}

TEST(ParkingPlan, ALeadInTwoArcsAndATailReachTheParkedPoseFromTheRoad)
{
  const auto start = on_road(0.10 + 0.72 + 0.15);
  const auto plan = plan_reverse_two_arc(start, kBay, kCar, kRadius, kSpacing, 0.10, 0.2);
  ASSERT_TRUE(plan);
  ASSERT_GT(plan->poses.size(), 10u);
  EXPECT_NEAR(plan->poses.front().x, start.x, 1e-9);
  EXPECT_NEAR(plan->poses.front().y, start.y, 1e-9);
  const auto goal = parked_axle(kBay, kCar);
  EXPECT_NEAR(plan->poses.back().x, goal.x, 2e-3);
  EXPECT_NEAR(plan->poses.back().y, goal.y, 2e-3);
  EXPECT_NEAR(wrap(plan->poses.back().yaw - goal.yaw), 0.0, 2e-3);
  EXPECT_NEAR(plan->tail_m, 0.10, 1e-9);
  // The arcs begin 0.717 m (their run) + 0.10 (the tail) - 0.10 (the parked axle behind the
  // centre) = 0.717 m along the bay; the car stood at 0.97, so it backs 0.253 m straight first.
  EXPECT_NEAR(plan->lead_m, 0.253, 0.01);
  // 0.354 m of shift with two 0.45 m arcs is a turn of about 53 degrees each.
  EXPECT_NEAR(plan->arc_angle_rad * 180.0 / kPi, 52.7, 0.5);
  double length = 0.0;
  for (std::size_t i = 1; i < plan->poses.size(); ++i) {
    const double step = std::hypot(
      plan->poses[i].x - plan->poses[i - 1].x, plan->poses[i].y - plan->poses[i - 1].y);
    EXPECT_LE(step, kSpacing * 1.05);
    length += step;
  }
  EXPECT_NEAR(length, plan->length_m, 0.01);
}

TEST(ParkingPlan, TheSweptFootprintClearsParkedCarsInBothNeighbourBays)
{
  const auto plan = plan_reverse_two_arc(
    on_road(0.10 + 0.72 + 0.15), kBay, kCar, kRadius, kSpacing, 0.10, 0.2);
  ASSERT_TRUE(plan);
  // Parked cars 0.36 x 0.20 m in the bays 0.785 m either side (the bay pitch).
  for (const double u : {0.785, -0.785}) {
    EXPECT_GT(swept_clearance_to_box(plan->poses, kBay, kCar, u, 0.0, 0.18, 0.10), 0.02) << u;
  }
}

TEST(ParkingPlan, ALargerRadiusStillClearsTheParkedCarsAndTheMarkedBay)
{
  // The sim's car turns about 20 percent slower than commanded and lags, so the mission plans its
  // arcs at 0.60 m to leave steering for the closed loop.
  const double radius = 0.60;
  const auto plan = plan_reverse_two_arc(
    on_road(0.10 + 0.95 + 0.15), kBay, kCar, radius, kSpacing, 0.10, 0.2);
  ASSERT_TRUE(plan);
  EXPECT_NEAR(plan->arc_angle_rad * 180.0 / kPi, 46.0, 1.5);
  // The sim's parked cars stand 0.12 m toward the far end of their bays.
  for (const double u : {0.785 + 0.12, -0.785 - 0.12}) {
    EXPECT_GT(swept_clearance_to_box(plan->poses, kBay, kCar, u, 0.0, 0.18, 0.10), 0.02) << u;
  }
}

TEST(ParkingPlan, TheStartIsRefusedWhenTheCarStandsTooFarPastTheBay)
{
  // Too far along: the arcs alone already pass the parked place (no tail left).
  EXPECT_FALSE(plan_reverse_two_arc(
      on_road(0.10 + 0.60), kBay, kCar, kRadius, kSpacing, 0.10, 0.2));
  // A shift beyond what two arcs of this radius cover (4 R).
  EXPECT_FALSE(plan_reverse_two_arc(
      in_bay(kBay, 1.2, -1.9, 0.0), kBay, kCar, kRadius, kSpacing, 0.10, 0.2));
  // A start heading too far from the bay's.
  EXPECT_FALSE(plan_reverse_two_arc(on_road(1.0, 0.5), kBay, kCar, kRadius, kSpacing, 0.10, 0.2));
}

TEST(ParkingPlan, ACarOnTheOtherSideOfTheBayMirrorsTheManeuver)
{
  const auto start = in_bay(kBay, 0.10 + 0.72 + 0.15, 0.354, 0.0);
  const auto plan = plan_reverse_two_arc(start, kBay, kCar, kRadius, kSpacing, 0.10, 0.2);
  ASSERT_TRUE(plan);
  const auto goal = parked_axle(kBay, kCar);
  EXPECT_NEAR(plan->poses.back().x, goal.x, 2e-3);
  EXPECT_NEAR(plan->poses.back().y, goal.y, 2e-3);
}

TEST(ParkingPlan, ASmallStartHeadingErrorStillEndsParallelToTheBay)
{
  const auto plan = plan_reverse_two_arc(
    on_road(0.10 + 0.72 + 0.15, 0.05), kBay, kCar, kRadius, kSpacing, 0.10, 0.2);
  ASSERT_TRUE(plan);
  const auto goal = parked_axle(kBay, kCar);
  EXPECT_NEAR(plan->poses.back().x, goal.x, 2e-3);
  EXPECT_NEAR(plan->poses.back().y, goal.y, 2e-3);
  EXPECT_NEAR(wrap(plan->poses.back().yaw - goal.yaw), 0.0, 2e-3);
}

TEST(ParkingPlan, TheStartOffsetIsTheArcsRunPlusTheTail)
{
  const auto offset = maneuver_start_offset(0.354, kRadius, 0.10);
  ASSERT_TRUE(offset);
  // Standing exactly that far (plus the parked axle's 0.10 behind the centre) needs no lead-in.
  const auto plan = plan_reverse_two_arc(
    on_road(-0.10 + *offset + 0.0), kBay, kCar, kRadius, kSpacing, 0.10, 0.2);
  ASSERT_TRUE(plan);
  EXPECT_NEAR(plan->lead_m, 0.0, 1e-6);
  EXPECT_FALSE(maneuver_start_offset(1.9, kRadius, 0.10));
}

TEST(ParkingPlan, TheBayPoseCheckMeasuresClearanceToTheLinesAndTheHeading)
{
  const auto centred = check_bay_pose(parked_axle(kBay, kCar), kBay, kCar);
  // Across: 0.175 - 0.125; along: 0.3825 - 0.20.
  EXPECT_NEAR(centred.clearance_m, 0.05, 1e-9);
  EXPECT_NEAR(centred.heading_error_rad, 0.0, 1e-9);
  const auto off = check_bay_pose(in_bay(kBay, -0.1, 0.10, 0.0), kBay, kCar);
  EXPECT_NEAR(off.clearance_m, -0.05, 1e-9);
  const auto turned = check_bay_pose(in_bay(kBay, -0.1, 0.0, 0.1), kBay, kCar);
  EXPECT_NEAR(turned.heading_error_rad, 0.1, 1e-9);
  EXPECT_LT(turned.clearance_m, 0.05);
}

TEST(ParkingPlan, ARearTrackerSeesThePathAheadMirroredIntoForwardX)
{
  const auto plan = plan_reverse_two_arc(
    on_road(0.10 + 0.72 + 0.15), kBay, kCar, kRadius, kSpacing, 0.10, 0.2);
  ASSERT_TRUE(plan);
  const auto car = plan->poses.front();
  const auto at_start = mirror_reverse_reference(plan->poses, car, 0);
  EXPECT_EQ(at_start.nearest, 0u);
  ASSERT_GT(at_start.points.size(), 10u);
  // The path runs backward from the car, so mirrored it runs forward: first straight (the
  // lead-in), then bending to the left (the car turns left to reverse toward the bay on its left).
  EXPECT_GT(at_start.points[5].x, 0.0);
  EXPECT_LT(at_start.points[5].x, at_start.points[10].x);
  EXPECT_NEAR(at_start.points[10].y, 0.0, 1e-9);
  const auto bend = static_cast<std::size_t>((plan->lead_m + 0.2) / kSpacing);
  EXPECT_GT(at_start.points[bend].y, 0.0);
  EXPECT_NEAR(at_start.remaining_m, plan->length_m, 0.03);
  EXPECT_NEAR(at_start.cross_track_m, 0.0, 1e-9);
  // Halfway: the nearest index moves on and never goes back.
  const auto middle = plan->poses[plan->poses.size() / 2];
  const auto later = mirror_reverse_reference(plan->poses, middle, 0);
  EXPECT_EQ(later.nearest, plan->poses.size() / 2);
  const auto kept = mirror_reverse_reference(plan->poses, plan->poses.front(), later.nearest);
  EXPECT_EQ(kept.nearest, later.nearest);
  // At the end there is nothing ahead.
  const auto end = mirror_reverse_reference(plan->poses, plan->poses.back(), 0);
  EXPECT_EQ(end.nearest, plan->poses.size() - 1);
  EXPECT_LT(end.remaining_m, 1e-9);
}
// The correction move (D7): a short move in the bay's frame from where the car stands to the
// bay's pose, forward or backward, whichever has the room.
TEST(ParkingPlan, ACorrectionMovesBackFromTheFrontOfTheBayAndEndsStraightInTheLane)
{
  const auto parked_u = -0.10;
  // 8 mm to the left, 4 degrees off, 0.08 m ahead of the parked place (toward the open end).
  const auto start = in_bay(kBay, parked_u + 0.08, 0.008, 4.0 * kPi / 180.0);
  const auto plan = plan_correction(start, kBay, kCar, 0.50, kSpacing, 0.04, 0.04);
  ASSERT_TRUE(plan);
  EXPECT_TRUE(plan->backward);
  EXPECT_NEAR(plan->poses.front().x, start.x, 1e-9);
  EXPECT_NEAR(plan->poses.front().y, start.y, 1e-9);
  const auto end = check_bay_pose(plan->poses.back(), kBay, kCar);
  EXPECT_NEAR(end.heading_error_rad, 0.0, 1e-3);
  EXPECT_GT(end.clearance_m, check_bay_pose(start, kBay, kCar).clearance_m);
  // On the bay's centre line again: the end pose, in the bay frame, is at v = 0.
  const double c = std::cos(kBay.centre.yaw);
  const double s = std::sin(kBay.centre.yaw);
  const double v_end = -s * (plan->poses.back().x - kBay.centre.x) + c * (plan->poses.back().y - kBay.centre.y);
  EXPECT_NEAR(v_end, 0.0, 2e-3);
  // It keeps clear of the bay's end lines all the way and is a short move.
  for (const auto & pose : plan->poses) {
    EXPECT_GT(check_bay_pose(pose, kBay, kCar).clearance_m, 0.0);
  }
  EXPECT_LT(plan->length_m, 0.30);
}

TEST(ParkingPlan, ACorrectionTooBigForTheRoomRemovesWhatTheCarCanFollowAndNoMore)
{
  // 3 cm across needs far more run than the bay leaves: the move is the part a car of this
  // radius can make in it, so it ends closer to the centre line but not on it.
  const auto start = in_bay(kBay, -0.10, 0.03, 0.0);
  const auto plan = plan_correction(start, kBay, kCar, 0.50, kSpacing, 0.04, 0.04);
  ASSERT_TRUE(plan);
  const double c = std::cos(kBay.centre.yaw);
  const double s = std::sin(kBay.centre.yaw);
  const double v_end = -s * (plan->poses.back().x - kBay.centre.x) + c * (plan->poses.back().y - kBay.centre.y);
  EXPECT_LT(std::abs(v_end), 0.03 - 0.002);
  EXPECT_GT(std::abs(v_end), 0.002);
  EXPECT_LT(v_end, 0.03);
}

TEST(ParkingPlan, ACorrectionGoesForwardWhenTheCarStandsFarBackInTheBay)
{
  const auto start = in_bay(kBay, -0.10 - 0.08, -0.004, -2.0 * kPi / 180.0);
  const auto plan = plan_correction(start, kBay, kCar, 0.50, kSpacing, 0.04, 0.04);
  ASSERT_TRUE(plan);
  EXPECT_FALSE(plan->backward);
  EXPECT_NEAR(check_bay_pose(plan->poses.back(), kBay, kCar).heading_error_rad, 0.0, 1e-3);
}

TEST(ParkingPlan, ACorrectionIsGentleAndSpacedLikeAnyOtherPath)
{
  const auto plan = plan_correction(
    in_bay(kBay, -0.10, 0.03, 0.05), kBay, kCar, 0.50, kSpacing, 0.04, 0.04);
  ASSERT_TRUE(plan);
  ASSERT_GT(plan->poses.size(), 4u);
  for (std::size_t i = 1; i < plan->poses.size(); ++i) {
    const double step = std::hypot(
      plan->poses[i].x - plan->poses[i - 1].x, plan->poses[i].y - plan->poses[i - 1].y);
    EXPECT_LE(step, kSpacing * 1.05);
    // The heading changes no faster than a circle of the radius would turn it.
    EXPECT_LE(std::abs(wrap(plan->poses[i].yaw - plan->poses[i - 1].yaw)) / step, 1.0 / 0.50 * 1.1);
  }
}

TEST(ParkingPlan, ACorrectionIsRefusedWhenTheBayHasNoRoomToMoveIn)
{
  // A bay barely longer than the car: no room to move even a little.
  const BayFrame tight{{10.19, 0.546, kPi}, 0.43, 0.35};
  EXPECT_FALSE(plan_correction(parked_axle(tight, kCar), tight, kCar, 0.50, kSpacing, 0.04, 0.04));
  // Nor does it start from a pose that is not finite.
  EXPECT_FALSE(plan_correction(AxlePose{std::nan(""), 0.0, 0.0}, kBay, kCar, 0.50, kSpacing, 0.04, 0.04));
}

TEST(ParkingPlan, AForwardTrackerSeesTheCorrectionAheadUnmirrored)
{
  const auto plan = plan_correction(
    in_bay(kBay, -0.10 - 0.08, 0.0, 0.0), kBay, kCar, 0.50, kSpacing, 0.04, 0.04);
  ASSERT_TRUE(plan);
  ASSERT_FALSE(plan->backward);
  const auto forward = mirror_reverse_reference(plan->poses, plan->poses.front(), 0, false);
  ASSERT_GT(forward.points.size(), 4u);
  EXPECT_GT(forward.points.back().x, 0.1);
  const auto backward = mirror_reverse_reference(plan->poses, plan->poses.front(), 0);
  EXPECT_LT(backward.points.back().x, -0.1);
}

TEST(ParkingPlan, APaddedReferenceRunsPastTheEndAlongTheFinalHeadingAndKeepsTheRemainingLength)
{
  const auto plan = plan_reverse_two_arc(
    on_road(0.10 + 0.72 + 0.15), kBay, kCar, kRadius, kSpacing, 0.10, 0.2);
  ASSERT_TRUE(plan);
  const auto car = plan->poses.back();
  const auto plain = mirror_reverse_reference(plan->poses, plan->poses.front(), 0);
  const auto padded = mirror_reverse_reference(plan->poses, plan->poses.front(), 0, true, 0.30);
  EXPECT_DOUBLE_EQ(padded.remaining_m, plain.remaining_m);
  ASSERT_GT(padded.points.size(), plain.points.size());
  const auto last = plain.points.back();
  const auto tip = padded.points.back();
  EXPECT_GE(std::hypot(tip.x - last.x, tip.y - last.y), 0.30 - 1e-9);
  // Along the final heading: seen from the car at the end, the reverse path continues straight back.
  const auto from_end = mirror_reverse_reference(plan->poses, car, plan->poses.size() - 1, true, 0.30);
  ASSERT_GT(from_end.points.size(), 2u);
  EXPECT_NEAR(from_end.points.back().y, 0.0, 1e-9);
  EXPECT_GE(from_end.points.back().x, 0.30 - 1e-9);
  EXPECT_LT(from_end.remaining_m, 1e-9);
  // A forward move pads forward.
  const auto forward = mirror_reverse_reference(plan->poses, car, plan->poses.size() - 1, false, 0.30);
  EXPECT_GE(forward.points.back().x, 0.30 - 1e-9);
  EXPECT_NEAR(forward.points.back().y, 0.0, 1e-9);
}
}  // namespace uamc
