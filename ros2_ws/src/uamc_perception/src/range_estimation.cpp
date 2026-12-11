#include "range_estimation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "opencv2/calib3d.hpp"
#include "opencv2/core.hpp"
#include "uamc_assessment/angle.hpp"

namespace uamc::observation
{
namespace
{

// The unit-depth ray (x, y, 1) of a pixel in the camera's optical frame, undistorted through the
// calibration (the same model the lane projection uses). Empty when the calibration is unusable.
bool pixel_ray(const CameraCalibration & model, double u, double v, double & x, double & y)
{
  if (!(model.fx > 0.0) || !(model.fy > 0.0) || !std::isfinite(u) || !std::isfinite(v)) {
    return false;
  }
  if (model.distortion.empty()) {
    x = (u - model.cx) / model.fx;
    y = (v - model.cy) / model.fy;
    return true;
  }
  const cv::Matx33d k(model.fx, 0, model.cx, 0, model.fy, model.cy, 0, 0, 1);
  std::vector<cv::Point2d> in{{u, v}};
  std::vector<cv::Point2d> out;
  cv::undistortPoints(in, out, k, model.distortion);
  if (out.empty() || !std::isfinite(out[0].x) || !std::isfinite(out[0].y)) {
    return false;
  }
  x = out[0].x;
  y = out[0].y;
  return true;
}

Placement refuse(const std::string & reason)
{
  Placement placement;
  placement.reason = reason;
  return placement;
}

void fill_polar(Placement & placement)
{
  placement.range_m = std::hypot(placement.ahead_m, placement.left_m);
  placement.bearing_rad = std::atan2(placement.left_m, placement.ahead_m);
}

}  // namespace

bool cut_by_vertical_edge(const PixelBox & box, int image_height_px, double margin_px)
{
  if (image_height_px <= 0) {return false;}
  return box.cy - box.height / 2.0 <= margin_px ||
         box.cy + box.height / 2.0 >= static_cast<double>(image_height_px) - margin_px;
}

Placement place_by_known_size(
  const CameraGeometry & camera, const PixelBox & box, double real_height_m,
  const KnownSizeOptions & options)
{
  if (!(real_height_m > 0.0) || !std::isfinite(real_height_m)) {
    return refuse("no real size for this class");
  }
  if (!std::isfinite(box.height) || !std::isfinite(box.cx) || !std::isfinite(box.cy)) {
    return refuse("box is not finite");
  }
  if (cut_by_vertical_edge(box, options.image_height_px, options.edge_margin_px)) {
    return refuse("box cut by the image edge (height is truncated)");
  }
  if (box.height < options.min_height_px) {
    return refuse("box too small for a range");
  }
  double rx = 0.0;
  double ry = 0.0;
  if (!pixel_ray(camera.calibration, box.cx, box.cy, rx, ry)) {
    return refuse("camera calibration unusable");
  }
  const double depth = camera.calibration.fy * real_height_m / box.height;
  const tf2::Transform body_from_camera = camera.camera_from_body.inverse();
  const tf2::Vector3 point = body_from_camera * tf2::Vector3(depth * rx, depth * ry, depth);
  Placement placement;
  placement.valid = true;
  placement.ahead_m = point.x();
  placement.left_m = point.y();
  fill_polar(placement);
  // Depth error from the box height's pixel error, spread over the (small) lateral share.
  const double sigma = depth * depth * options.pixel_sigma /
    (camera.calibration.fy * real_height_m);
  placement.variance_m2 = sigma * sigma;
  return placement;
}

BearingSpan box_bearing_span(const CameraGeometry & camera, const PixelBox & box)
{
  BearingSpan span;
  if (!std::isfinite(box.cx) || !std::isfinite(box.cy) || !std::isfinite(box.width) ||
    !(box.width > 0.0))
  {
    return span;
  }
  double lx = 0.0;
  double ly = 0.0;
  double rx = 0.0;
  double ry = 0.0;
  if (!pixel_ray(camera.calibration, box.cx - box.width / 2.0, box.cy, lx, ly) ||
    !pixel_ray(camera.calibration, box.cx + box.width / 2.0, box.cy, rx, ry))
  {
    return span;
  }
  const tf2::Transform body_from_camera = camera.camera_from_body.inverse();
  const tf2::Vector3 origin = body_from_camera.getOrigin();
  const tf2::Matrix3x3 & basis = body_from_camera.getBasis();
  const tf2::Vector3 to_left = basis * tf2::Vector3(lx, ly, 1.0);
  const tf2::Vector3 to_right = basis * tf2::Vector3(rx, ry, 1.0);
  span.left_rad = std::atan2(to_left.y(), to_left.x());
  span.right_rad = std::atan2(to_right.y(), to_right.x());
  if (span.right_rad > span.left_rad) {
    std::swap(span.left_rad, span.right_rad);
  }
  span.origin_x = origin.x();
  span.origin_y = origin.y();
  span.valid = true;
  return span;
}

std::vector<BodyPoint> scan_points(
  const uamc_assessment::Scan & scan, const uamc_assessment::ScanTransform & base_from_scan)
{
  std::vector<BodyPoint> points;
  points.reserve(scan.ranges.size());
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
      continue;
    }
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double sx = range * std::cos(angle);
    const double sy = range * std::sin(angle);
    const auto & r = base_from_scan.rotation;
    points.push_back({base_from_scan.origin_x + r[0][0] * sx + r[0][1] * sy,
        base_from_scan.origin_y + r[1][0] * sx + r[1][1] * sy});
  }
  return points;
}

Placement place_by_lidar(
  const std::vector<BodyPoint> & points, const BearingSpan & span, const LidarOptions & options)
{
  if (!span.valid) {
    return refuse("no bearing span for the box");
  }
  struct Candidate
  {
    double range;
    BodyPoint point;
  };
  std::vector<Candidate> inside;
  for (const auto & p : points) {
    const double dx = p.x - span.origin_x;
    const double dy = p.y - span.origin_y;
    const double bearing = std::atan2(dy, dx);
    // Compare as angles relative to the span's edges, so the wrap at pi cannot matter.
    if (uamc_assessment::wrap_angle(bearing - span.right_rad) >= -options.margin_rad &&
      uamc_assessment::wrap_angle(span.left_rad - bearing) >= -options.margin_rad &&
      std::abs(uamc_assessment::wrap_angle(bearing - 0.5 * (span.left_rad + span.right_rad))) <
      uamc_assessment::PI / 2.0)
    {
      inside.push_back({std::hypot(dx, dy), p});
    }
  }
  if (inside.size() < options.min_points) {
    return refuse("too few LiDAR returns inside the box's bearing span");
  }
  std::sort(inside.begin(), inside.end(),
    [](const Candidate & a, const Candidate & b) {return a.range < b.range;});
  // The nearest `min_points` returns that lie within one cluster gap of each other.
  const size_t n = options.min_points;
  for (size_t start = 0; start + n <= inside.size(); ++start) {
    if (inside[start + n - 1].range - inside[start].range > options.cluster_gap_m) {
      continue;
    }
    size_t end = start + n;
    while (end < inside.size() && inside[end].range - inside[end - 1].range <= options.cluster_gap_m) {
      ++end;
    }
    double sx = 0.0;
    double sy = 0.0;
    for (size_t i = start; i < end; ++i) {
      sx += inside[i].point.x;
      sy += inside[i].point.y;
    }
    Placement placement;
    placement.valid = true;
    placement.points = end - start;
    placement.ahead_m = sx / static_cast<double>(placement.points);
    placement.left_m = sy / static_cast<double>(placement.points);
    fill_polar(placement);
    const double depth = inside[end - 1].range - inside[start].range;
    placement.variance_m2 = options.sigma_m * options.sigma_m + 0.25 * depth * depth;
    return placement;
  }
  return refuse("LiDAR returns inside the box's span do not form a cluster");
}

}  // namespace uamc::observation
