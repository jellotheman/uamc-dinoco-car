#include "uamc_mission/parking_plan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "uamc_assessment/angle.hpp"

namespace uamc
{
namespace
{
// A pose in the bay's frame: u along the parked heading, v to its left, h the heading
// relative to it.
struct BayPose
{
  double u;
  double v;
  double h;
};

BayPose to_bay(const BayFrame & bay, const AxlePose & pose)
{
  const double c = std::cos(bay.centre.yaw);
  const double s = std::sin(bay.centre.yaw);
  const double dx = pose.x - bay.centre.x;
  const double dy = pose.y - bay.centre.y;
  return {c * dx + s * dy, -s * dx + c * dy, uamc_assessment::wrap_angle(pose.yaw - bay.centre.yaw)};
}

AxlePose from_bay(const BayFrame & bay, const BayPose & pose)
{
  const double c = std::cos(bay.centre.yaw);
  const double s = std::sin(bay.centre.yaw);
  return {bay.centre.x + c * pose.u - s * pose.v, bay.centre.y + s * pose.u + c * pose.v,
    uamc_assessment::wrap_angle(bay.centre.yaw + pose.h)};
}

using Corners = std::array<std::array<double, 2>, 4>;

// The footprint's corners (u, v) for a car at `pose` in the bay's frame.
Corners corners(const BayPose & pose, const ParkingFootprint & footprint)
{
  const double c = std::cos(pose.h);
  const double s = std::sin(pose.h);
  Corners result{};
  const double offsets[4][2] = {
    {footprint.front_m, footprint.half_width_m}, {footprint.front_m, -footprint.half_width_m},
    {-footprint.rear_m, -footprint.half_width_m}, {-footprint.rear_m, footprint.half_width_m}};
  for (int i = 0; i < 4; ++i) {
    result[i] = {pose.u + offsets[i][0] * c - offsets[i][1] * s,
      pose.v + offsets[i][0] * s + offsets[i][1] * c};
  }
  return result;
}

double point_segment_distance(
  const std::array<double, 2> & p, const std::array<double, 2> & a, const std::array<double, 2> & b)
{
  const double dx = b[0] - a[0];
  const double dy = b[1] - a[1];
  const double length2 = dx * dx + dy * dy;
  const double t = length2 > 0.0 ?
    std::clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2, 0.0, 1.0) : 0.0;
  return std::hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy));
}

bool inside(const Corners & polygon, const std::array<double, 2> & p)
{
  bool positive = false;
  bool negative = false;
  for (int i = 0; i < 4; ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % 4];
    const double cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    positive = positive || cross > 0.0;
    negative = negative || cross < 0.0;
  }
  return !(positive && negative);
}

// Distance between two convex quadrilaterals; -1 when they overlap.
double polygon_distance(const Corners & a, const Corners & b)
{
  for (const auto & p : a) {
    if (inside(b, p)) {return -1.0;}
  }
  for (const auto & p : b) {
    if (inside(a, p)) {return -1.0;}
  }
  double best = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      best = std::min(best, point_segment_distance(a[i], b[j], b[(j + 1) % 4]));
      best = std::min(best, point_segment_distance(b[i], a[j], a[(j + 1) % 4]));
    }
  }
  return best;
}

// Where two equal arcs and a tail leave a car that starts at heading `h0` and must shift `shift`
// (positive, toward the left of the bay's heading), in the frame mirrored so the shift is
// positive. Closed form: with curvature k = 1/R the first arc turns the heading from h0 to h1
// (reversing with the steering to the left turns it clockwise), the second turns it back to zero.
struct Arcs
{
  double h1;
  double du;
};

std::optional<Arcs> solve_arcs(double h0, double shift, double radius)
{
  const double k = 1.0 / radius;
  const double c = (std::cos(h0) + 1.0 - k * shift) / 2.0;
  if (c < -1.0 || c > 1.0) {return std::nullopt;}
  const double h1 = -std::acos(c);
  if (h1 > h0) {return std::nullopt;}
  return Arcs{h1, (2.0 * std::sin(h1) - std::sin(h0)) / k};
}
}  // namespace

AxlePose parked_axle(const BayFrame & bay, const ParkingFootprint & footprint)
{
  return from_bay(bay, {-(footprint.front_m - footprint.rear_m) / 2.0, 0.0, 0.0});
}

std::optional<double> maneuver_start_offset(double lateral_m, double radius_m, double tail_m)
{
  const auto arcs = solve_arcs(0.0, std::abs(lateral_m), radius_m);
  if (!arcs) {return std::nullopt;}
  return -arcs->du + tail_m;
}

std::optional<ReversePlan> plan_reverse_two_arc(
  const AxlePose & start, const BayFrame & bay, const ParkingFootprint & footprint,
  double radius_m, double spacing_m, double min_tail_m, double max_start_yaw_rad)
{
  if (!(radius_m > 0.0) || !(spacing_m > 0.0) || !(min_tail_m >= 0.0)) {return std::nullopt;}
  const auto from = to_bay(bay, start);
  if (!std::isfinite(from.u) || !std::isfinite(from.v) || std::abs(from.h) > max_start_yaw_rad) {
    return std::nullopt;
  }
  const double goal_u = -(footprint.front_m - footprint.rear_m) / 2.0;
  // The mirrored frame in which the shift is toward positive v.
  const double sigma = from.v > 0.0 ? -1.0 : 1.0;
  const double h0 = sigma * from.h;
  const double v0 = sigma * from.v;
  const double k = 1.0 / radius_m;

  // The arcs sit at the end of the path, next to the bay, where they clear the neighbours: the car
  // first backs straight along its heading by `lead` (zero when it stands where the arcs begin),
  // then makes the arcs, then the tail. The arcs' shift depends on where the lead-in leaves the
  // car sideways, so settle `lead` by a few passes.
  double lead = 0.0;
  std::optional<Arcs> arcs;
  for (int pass = 0; pass < 8; ++pass) {
    arcs = solve_arcs(h0, -(v0 - lead * std::sin(h0)), radius_m);
    if (!arcs) {return std::nullopt;}
    lead = (from.u + arcs->du - goal_u - min_tail_m) / std::cos(h0);
  }
  if (lead < -1e-9) {return std::nullopt;}
  lead = std::max(lead, 0.0);
  const double shift = -(v0 - lead * std::sin(h0));
  arcs = solve_arcs(h0, shift, radius_m);
  if (!arcs || shift < -1e-9) {return std::nullopt;}

  const double h1 = arcs->h1;
  const double first = (h0 - h1) / k;
  const double second = -h1 / k;
  // The pose after the lead-in, and at the end of each arc.
  const double ua = from.u - lead * std::cos(h0);
  const double va = v0 - lead * std::sin(h0);
  const double u1 = ua + (std::sin(h1) - std::sin(h0)) / k;
  const double v1 = va + (std::cos(h0) - std::cos(h1)) / k;
  const double u2 = u1 + std::sin(h1) / k;
  const double v2 = v1 + (1.0 - std::cos(h1)) / k;
  const double total = lead + first + second + min_tail_m;

  ReversePlan plan;
  plan.arc_angle_rad = h0 - h1;
  plan.lead_m = lead;
  plan.tail_m = min_tail_m;
  plan.length_m = total;
  const int steps = std::max(1, static_cast<int>(std::ceil(total / spacing_m)));
  for (int i = 0; i <= steps; ++i) {
    double s = total * i / steps;
    BayPose pose{};
    if (s <= lead) {
      pose = {from.u - s * std::cos(h0), v0 - s * std::sin(h0), h0};
    } else if ((s -= lead) <= first) {
      const double h = h0 - k * s;
      pose = {ua + (std::sin(h) - std::sin(h0)) / k, va + (std::cos(h0) - std::cos(h)) / k, h};
    } else if ((s -= first) <= second) {
      const double h = h1 + k * s;
      pose = {u1 - (std::sin(h) - std::sin(h1)) / k, v1 + (std::cos(h) - std::cos(h1)) / k, h};
    } else {
      s -= second;
      pose = {u2 - s, v2, 0.0};
    }
    plan.poses.push_back(from_bay(bay, {pose.u, sigma * pose.v, sigma * pose.h}));
  }
  return plan;
}

namespace
{
// A cubic from (v0, slope m0) at x = 0 to (v1, slope m1) at x = 1 over `run` along the bay.
struct Cubic
{
  double v0, m0, v1, m1, run;
  double v(double x) const
  {
    return (2 * x * x * x - 3 * x * x + 1) * v0 + (x * x * x - 2 * x * x + x) * m0 +
           (-2 * x * x * x + 3 * x * x) * v1 + (x * x * x - x * x) * m1;
  }
  // dv/du and d2v/du2.
  double slope(double x) const
  {
    return ((6 * x * x - 6 * x) * v0 + (3 * x * x - 4 * x + 1) * m0 +
           (-6 * x * x + 6 * x) * v1 + (3 * x * x - 2 * x) * m1) / run;
  }
  double bend(double x) const
  {
    return ((12 * x - 6) * v0 + (6 * x - 4) * m0 + (-12 * x + 6) * v1 + (6 * x - 2) * m1) /
           (run * run);
  }
  double curvature(double x) const
  {
    const double p = slope(x);
    return std::abs(bend(x)) / std::pow(1.0 + p * p, 1.5);
  }
};
}  // namespace

std::optional<CorrectionPlan> plan_correction(
  const AxlePose & start, const BayFrame & bay, const ParkingFootprint & footprint,
  double radius_m, double spacing_m, double tail_m, double edge_margin_m)
{
  if (!(radius_m > 0.0) || !(spacing_m > 0.0) || !(tail_m >= 0.0)) {return std::nullopt;}
  const auto from = to_bay(bay, start);
  if (!std::isfinite(from.u) || !std::isfinite(from.v) || !std::isfinite(from.h) ||
    std::abs(from.h) > 0.5)
  {
    return std::nullopt;
  }
  // How far the axle may travel each way before a corner of the footprint is within the margin
  // of the bay's end lines.
  const double room_forward = bay.length_m / 2.0 - footprint.front_m - edge_margin_m - from.u;
  const double room_backward = from.u - (-bay.length_m / 2.0 + footprint.rear_m + edge_margin_m);
  const bool backward = room_backward >= room_forward;
  const double run = std::min(std::max(backward ? room_backward : room_forward, 0.0) - tail_m, 0.25);
  if (run < 0.05) {return std::nullopt;}
  const double sign = backward ? -1.0 : 1.0;
  // The path's own parameter x runs 0 to 1 along the move, so u = u0 + sign * run * x and the
  // slopes in x are the slopes in u times sign * run. Ease the demand until a car of the radius
  // can follow it: the end lateral offset and slope keep a fraction `keep` of the start's.
  const double m0 = std::tan(from.h) * sign * run;
  Cubic path{from.v, m0, 0.0, 0.0, sign * run};
  double keep = 0.0;
  for (; keep < 1.0; keep += 0.05) {
    path.v1 = keep * from.v;
    path.m1 = keep * m0;
    double worst = 0.0;
    for (int i = 0; i <= 40; ++i) {worst = std::max(worst, path.curvature(i / 40.0));}
    if (worst * radius_m <= 1.0) {break;}
  }
  // `keep` found the first (smallest) fraction that is followable; the loop's end at 1.0 means
  // none was, and the car is left where it started.
  path.v1 = std::min(keep, 1.0) * from.v;
  path.m1 = std::min(keep, 1.0) * m0;

  CorrectionPlan plan;
  plan.backward = backward;
  const int steps = std::max(1, static_cast<int>(std::ceil(run / spacing_m)));
  for (int i = 0; i <= steps; ++i) {
    const double x = static_cast<double>(i) / steps;
    plan.poses.push_back(from_bay(bay, {from.u + sign * run * x, path.v(x),
        std::atan(path.slope(x))}));
  }
  const double end_u = from.u + sign * run;
  const double end_v = path.v(1.0);
  const double end_h = std::atan(path.slope(1.0));
  const int tail_steps = static_cast<int>(std::ceil(tail_m / spacing_m));
  for (int i = 1; i <= tail_steps; ++i) {
    const double d = tail_m * i / tail_steps;
    plan.poses.push_back(from_bay(bay, {end_u + sign * d * std::cos(end_h),
        end_v + sign * d * std::sin(end_h), end_h}));
  }
  for (std::size_t i = 1; i < plan.poses.size(); ++i) {
    plan.length_m += std::hypot(plan.poses[i].x - plan.poses[i - 1].x,
        plan.poses[i].y - plan.poses[i - 1].y);
  }
  return plan;
}

BayPoseCheck check_bay_pose(
  const AxlePose & axle, const BayFrame & bay, const ParkingFootprint & footprint)
{
  const auto pose = to_bay(bay, axle);
  BayPoseCheck result;
  result.clearance_m = std::numeric_limits<double>::infinity();
  for (const auto & corner : corners(pose, footprint)) {
    result.clearance_m = std::min({result.clearance_m, bay.length_m / 2.0 - std::abs(corner[0]),
        bay.width_m / 2.0 - std::abs(corner[1])});
  }
  result.heading_error_rad = std::abs(pose.h);
  return result;
}

double swept_clearance_to_box(
  const std::vector<AxlePose> & poses, const BayFrame & bay, const ParkingFootprint & footprint,
  double u_m, double v_m, double half_length_m, double half_width_m)
{
  const Corners box = {{{u_m + half_length_m, v_m + half_width_m},
      {u_m + half_length_m, v_m - half_width_m}, {u_m - half_length_m, v_m - half_width_m},
      {u_m - half_length_m, v_m + half_width_m}}};
  double best = std::numeric_limits<double>::infinity();
  for (const auto & pose : poses) {
    const double distance = polygon_distance(corners(to_bay(bay, pose), footprint), box);
    if (distance < 0.0) {return distance;}
    best = std::min(best, distance);
  }
  return best;
}

namespace
{
constexpr double kPadStepM = 0.02;
}  // namespace

MirroredReference mirror_reverse_reference(
  const std::vector<AxlePose> & poses, const AxlePose & car, std::size_t from_index, bool backward,
  double pad_m)
{
  MirroredReference result;
  if (poses.empty()) {return result;}
  from_index = std::min(from_index, poses.size() - 1);
  std::size_t nearest = from_index;
  double best = std::numeric_limits<double>::infinity();
  // The path never doubles back on itself, so the distance to it falls and then rises again;
  // stop at the first rise.
  for (std::size_t i = from_index; i < poses.size(); ++i) {
    const double distance = std::hypot(poses[i].x - car.x, poses[i].y - car.y);
    if (distance > best + 1e-12) {break;}
    if (distance < best) {
      best = distance;
      nearest = i;
    }
  }
  result.nearest = nearest;
  result.cross_track_m = best;
  const double c = std::cos(car.yaw);
  const double s = std::sin(car.yaw);
  for (std::size_t i = nearest; i < poses.size(); ++i) {
    const double dx = poses[i].x - car.x;
    const double dy = poses[i].y - car.y;
    result.points.push_back({(backward ? -1.0 : 1.0) * (c * dx + s * dy), -s * dx + c * dy});
    if (i > nearest) {
      result.remaining_m += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    }
  }
  // A tracker looks ahead further than the plan's last point: continue the reference straight
  // along the final heading (in the direction of travel) so it never steers at the end point.
  // `remaining_m` stays the real plan's.
  if (pad_m > 0.0 && !result.points.empty()) {
    const auto & end = poses.back();
    const double direction = backward ? -1.0 : 1.0;
    const int steps = static_cast<int>(std::ceil(pad_m / kPadStepM));
    for (int k = 1; k <= steps; ++k) {
      const double along = direction * std::min(pad_m, k * kPadStepM);
      const double dx = end.x + along * std::cos(end.yaw) - car.x;
      const double dy = end.y + along * std::sin(end.yaw) - car.y;
      result.points.push_back({(backward ? -1.0 : 1.0) * (c * dx + s * dy), -s * dx + c * dy});
    }
  }
  return result;
}
}  // namespace uamc
