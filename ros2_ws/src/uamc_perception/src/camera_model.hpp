#ifndef UAMC_PERCEPTION__CAMERA_MODEL_HPP_
#define UAMC_PERCEPTION__CAMERA_MODEL_HPP_

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "sensor_msgs/msg/camera_info.hpp"

namespace uamc
{
// Intrinsics that ground projection uses. `distortion` is empty for a pinhole camera and
// otherwise holds OpenCV-ordered coefficients: k1 k2 p1 p2 [k3 [k4 k5 k6]] (4 or 5 for
// plumb_bob, 8 for rational_polynomial).
struct CameraCalibration
{
  double fx{};
  double fy{};
  double cx{};
  double cy{};
  std::vector<double> distortion;
};

struct CameraCalibrationResult
{
  std::optional<CameraCalibration> calibration;
  std::string reason;  // Set when calibration is empty.
};

// Reads the intrinsics from a camera_info. With every D entry zero (the simulator) the camera
// is a pinhole taken from P, exactly as before. Otherwise D must be plumb_bob (4 or 5 entries)
// or rational_polynomial (8) and the camera matrix K is used, because the points are projected
// through D and not rectified. Any other model or size is rejected with a reason.
CameraCalibrationResult read_camera_calibration(const sensor_msgs::msg::CameraInfo & info);

// The one lens model (T8f-a). Everything that turns a ground or camera-frame point into a pixel, or
// a pixel into a ray, goes through these two functions: the lane projection (`GroundProjection`),
// the observation range and the offline evaluation. Points are in the optical frame (x right,
// y down, z forward).
//
// The pixel (column, row, unrounded) of a point `z` metres ahead of the lens, through the
// intrinsics and the distortion (OpenCV's model: radial k1 k2 [k3] over rational k4 k5 k6,
// tangential p1 p2). Empty when z <= 0.01 m or the distorted ray is not on the pole-free,
// positive-slope radial branch connected to the optical axis. The caller checks image bounds.
std::optional<std::pair<double, double>> project_to_pixel(
  const CameraCalibration & model, double x, double y, double z);

// The unit-depth ray (x, y, 1) of a pixel, undistorted through the calibration. False when the
// calibration or the pixel is unusable.
bool pixel_ray(const CameraCalibration & model, double u, double v, double & x, double & y);
}  // namespace uamc

#endif  // UAMC_PERCEPTION__CAMERA_MODEL_HPP_
