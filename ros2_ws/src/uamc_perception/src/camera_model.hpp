#ifndef UAMC_PERCEPTION__CAMERA_MODEL_HPP_
#define UAMC_PERCEPTION__CAMERA_MODEL_HPP_

#include <optional>
#include <string>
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
}  // namespace uamc

#endif  // UAMC_PERCEPTION__CAMERA_MODEL_HPP_
