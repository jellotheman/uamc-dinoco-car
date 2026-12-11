// Shared by the observation tests: the simulator's camera as a CameraGeometry and the projection
// of body points into its image, so tests build the boxes a detector would report.
#pragma once

#include <cmath>
#include <utility>

#include "opencv2/imgproc.hpp"
#include "range_estimation.hpp"

namespace uamc::observation
{
namespace
{

// The simulator's camera: 640 x 480, 1.5 rad horizontal field of view, 0.23 m ahead of the rear
// axle and 0.17 m above it (rear axle height 0.05 m), pitched down 0.30 rad.
constexpr double kFocal = 343.0;

inline CameraGeometry sim_camera(double pitch = 0.30)
{
  CameraGeometry camera;
  camera.calibration.fx = camera.calibration.fy = kFocal;
  camera.calibration.cx = 320.0;
  camera.calibration.cy = 240.0;
  // Optical frame: x right, y down, z forward. Body: x forward, y left, z up.
  // Camera axes in the body: optical z = (cos p, 0, -sin p), x = (0, -1, 0), y = (-sin p, 0, -cos p).
  const double c = std::cos(pitch);
  const double s = std::sin(pitch);
  tf2::Matrix3x3 body_from_camera(
    0, -s, c,
    -1, 0, 0,
    0, -c, -s);
  tf2::Transform body_from_cam(body_from_camera, tf2::Vector3(0.23, 0.0, 0.22));
  camera.camera_from_body = body_from_cam.inverse();
  return camera;
}

// Where a body point lands in the image (pinhole), to build the boxes the estimator is given.
inline std::pair<double, double> project(const CameraGeometry & camera, double x, double y, double z)
{
  const tf2::Vector3 p = camera.camera_from_body * tf2::Vector3(x, y, z);
  return {camera.calibration.cx + kFocal * p.x() / p.z(), camera.calibration.cy + kFocal * p.y() / p.z()};
}

inline PixelBox sign_box(const CameraGeometry & camera, double x, double y, double z, double size)
{
  const auto centre = project(camera, x, y, z);
  const tf2::Vector3 p = camera.camera_from_body * tf2::Vector3(x, y, z);
  const double pixels = kFocal * size / p.z();
  return {centre.first, centre.second, pixels, pixels};
}

constexpr int kWidth = 640;
constexpr int kHeight = 480;

// A BGR frame with a light housing standing `ahead` metres in front of the car, lamp `lit`
// (0 red, 1 yellow, 2 green, -1 none) glowing in `colour`. Returns the detector's box for it.
inline PixelBox draw_housing(cv::Mat & image, const CameraGeometry & camera, double ahead, double left, int lit,
  const cv::Scalar & colour)
{
  const double width = 0.06;
  const double height = 0.24;
  const auto top = project(camera, ahead, left, 0.24);
  const auto bottom = project(camera, ahead, left, 0.0);
  const double scale = std::abs(bottom.second - top.second) / height;
  const cv::Rect body(
    static_cast<int>(top.first - width * scale / 2), static_cast<int>(top.second),
    static_cast<int>(width * scale), static_cast<int>(bottom.second - top.second));
  cv::rectangle(image, body, cv::Scalar(18, 18, 18), cv::FILLED);
  const double lamp_z[3] = {0.20, 0.12, 0.04};
  if (lit >= 0) {
    const auto centre = project(camera, ahead, left, lamp_z[lit]);
    cv::circle(image, cv::Point(static_cast<int>(centre.first), static_cast<int>(centre.second)),
      std::max(2, static_cast<int>(0.0225 * scale)), colour, cv::FILLED);
  }
  const auto middle = project(camera, ahead, left, 0.12);
  return {middle.first, middle.second, width * scale, height * scale};
}

}  // namespace
}  // namespace uamc::observation
