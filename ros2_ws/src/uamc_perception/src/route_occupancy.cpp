#include "route_occupancy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace uamc::observation
{
namespace
{
using uamc_assessment::ConflictRegion;
using uamc_assessment::Coverage;

constexpr double kGeometryTolerance = 1e-8;
constexpr double kCameraRangeM = 2.5;
constexpr double kObjectHeightM = 0.10;
// A contact proves positive visibility without claiming an area of free space.
constexpr float kContactEvidence = std::numeric_limits<float>::min();

std::optional<ConflictRegion> rectangle(const std::vector<uamc_course::Point2> & p)
{
  if (p.size() != 4) {return std::nullopt;}
  const double ax = p[1].x - p[0].x, ay = p[1].y - p[0].y;
  const double bx = p[3].x - p[0].x, by = p[3].y - p[0].y;
  const double a = std::hypot(ax, ay), b = std::hypot(bx, by);
  if (!(a > kGeometryTolerance && b > kGeometryTolerance &&
    std::abs((ax * bx + ay * by) / (a * b)) < kGeometryTolerance &&
    std::hypot(p[2].x - p[0].x - ax - bx, p[2].y - p[0].y - ay - by) < kGeometryTolerance))
  {
    return std::nullopt;
  }
  return ConflictRegion{p[0].x + (ax + bx) / 2., p[0].y + (ay + by) / 2.,
    std::atan2(ay, ax), a / 2., b / 2.};
}

tf2::Transform map_from_region(const ConflictRegion & r)
{
  return tf2::Transform(tf2::Quaternion(tf2::Vector3(0., 0., 1.), r.yaw_rad),
    tf2::Vector3(r.center_x_m, r.center_y_m, 0.));
}

float geometric_fraction(const ConflictRegion & r, const CameraCoverage & view)
{
  if (!view.map_from_body || !view.camera || view.width <= 0 || view.height <= 0) {return 0.f;}
  const auto region_to_body = view.map_from_body->inverse() * map_from_region(r);
  const auto visible = [&](double x, double y) {
      auto p = region_to_body * tf2::Vector3(x, y, 0.);
      if (std::hypot(p.x(), p.y()) > kCameraRangeM) {return false;}
      for (double z : {view.ground_z, view.ground_z + kObjectHeightM}) {
        p.setZ(z);
        const auto q = view.camera->camera_from_body * p;
        const auto pixel = project_to_pixel(view.camera->calibration, q.x(), q.y(), q.z());
        if (!pixel || !(pixel->first >= 1. && pixel->first < view.width - 1. &&
          pixel->second >= 1. && pixel->second < view.height - 1.)) {return false;}
      }
      return true;
    };
  // Diagnostic only: cells touching the frustum boundary are not counted. Even a
  // geometrically full camera view cannot certify the absence of occlusion.
  constexpr int n = 12;
  const double dx = 2. * r.half_length_m / n, dy = 2. * r.half_width_m / n;
  int seen = 0;
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      const double x = -r.half_length_m + i * dx, y = -r.half_width_m + j * dy;
      seen += visible(x, y) && visible(x + dx, y) && visible(x, y + dy) &&
        visible(x + dx, y + dy) && visible(x + dx / 2., y + dy / 2.);
    }
  }
  return static_cast<float>(seen) / (n * n);
}

Coverage camera_veto(const ConflictRegion & r, const CameraCoverage & view)
{
  if (!view.map_from_body) {return view.hazards.empty() ? Coverage::Clear : Coverage::Unknown;}
  const auto region_from_body = map_from_region(r).inverse() * *view.map_from_body;
  const auto body_from_region = region_from_body.inverse();
  bool unresolved = false;
  for (const auto & hazard : view.hazards) {
    const auto & p = hazard.placement;
    if (p.valid) {
      const auto q = region_from_body * tf2::Vector3(p.ahead_m, p.left_m, 0.);
      const double dx = std::max(0., std::abs(q.x()) - r.half_length_m);
      const double dy = std::max(0., std::abs(q.y()) - r.half_width_m);
      if (std::hypot(dx, dy) <= 0.03 + std::sqrt(p.variance_m2)) {return Coverage::Occupied;}
    } else {
      const auto & b = hazard.bearing;
      if (!b.valid) {unresolved = true; continue;}
      const double mid = (b.left_rad + b.right_rad) / 2.;
      double left = -std::numeric_limits<double>::infinity();
      double right = -left;
      for (double x : {-r.half_length_m, r.half_length_m}) {
        for (double y : {-r.half_width_m, r.half_width_m}) {
          const auto q = body_from_region * tf2::Vector3(x, y, 0.);
          const double angle = std::remainder(std::atan2(q.y() - b.origin_y, q.x() - b.origin_x) -
            mid, 2. * std::acos(-1.));
          left = std::max(left, angle);
          right = std::min(right, angle);
        }
      }
      const double half = (b.left_rad - b.right_rad) / 2. + 0.03;
      const auto origin = region_from_body * tf2::Vector3(b.origin_x, b.origin_y, 0.);
      unresolved |= (std::abs(origin.x()) <= r.half_length_m &&
        std::abs(origin.y()) <= r.half_width_m) || (left >= -half && right <= half);
    }
  }
  return unresolved ? Coverage::Unknown : Coverage::Clear;
}

}  // namespace

uamc_assessment::ScanTransform scan_transform(const tf2::Transform & transform)
{
  const auto & p = transform.getOrigin();
  const auto & b = transform.getBasis();
  return {p.x(), p.y(), {{{b[0][0], b[0][1], b[0][2]}, {b[1][0], b[1][1], b[1][2]},
    {b[2][0], b[2][1], b[2][2]}}}};
}

RouteOccupancy::RouteOccupancy(const uamc_course::Overlay & overlay)
{
  for (const auto & zone : overlay.zones) {
    if (zone.kind == "crosswalk" || zone.kind == "roundabout_ring" ||
      zone.kind == "junction_conflict" || zone.kind == "junction_exit")
    {
      zones_.push_back({zone.id, rectangle(zone.polygon)});
    }
  }
  for (const auto & bay : overlay.parking_bays) {
    bays_.push_back({bay.id, ConflictRegion{bay.x, bay.y, bay.yaw_rad, bay.length_m / 2.,
          bay.width_m / 2.}});
  }
}

std::vector<RegionEvidence> RouteOccupancy::zones(const uamc_assessment::Scan & scan,
  const std::optional<uamc_assessment::ScanTransform> & map_from_scan,
  const CameraCoverage & camera) const
{
  std::vector<RegionEvidence> result;
  for (const auto & zone : zones_) {
    auto coverage = Coverage::Unknown;
    float fraction = 0.f;
    if (zone.rectangle) {
      const auto & r = *zone.rectangle;
      if (map_from_scan) {
        coverage = uamc_assessment::assess_conflict_region(scan, *map_from_scan, r).coverage;
      }
      const auto veto = camera_veto(r, camera);
      if (veto == Coverage::Occupied) {coverage = Coverage::Occupied;}
      if (coverage == Coverage::Clear && veto == Coverage::Unknown) {coverage = Coverage::Unknown;}
      fraction = coverage == Coverage::Clear ? 1.f : geometric_fraction(r, camera);
      if (coverage == Coverage::Occupied) {fraction = std::max(fraction, kContactEvidence);}
    }
    result.push_back({zone.id, coverage, fraction});
  }
  return result;
}

std::vector<RegionEvidence> RouteOccupancy::bays(const uamc_assessment::Scan & scan,
  const std::optional<uamc_assessment::ScanTransform> & map_from_scan) const
{
  std::vector<RegionEvidence> result;
  for (const auto & bay : bays_) {
    const auto coverage = map_from_scan ?
      uamc_assessment::assess_conflict_region(scan, *map_from_scan, *bay.rectangle).coverage :
      Coverage::Unknown;
    result.push_back({bay.id, coverage,
      coverage == Coverage::Clear ? 1.f : coverage == Coverage::Occupied ? kContactEvidence : 0.f});
  }
  return result;
}

}  // namespace uamc::observation
