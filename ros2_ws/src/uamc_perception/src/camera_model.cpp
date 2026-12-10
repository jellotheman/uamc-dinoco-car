#include "camera_model.hpp"

#include <algorithm>
#include <cmath>

namespace uamc
{
namespace
{
constexpr double ZERO_DISTORTION = 1e-8;

bool all_finite(const double * begin, const double * end)
{
  return std::all_of(begin, end, [](double value) {return std::isfinite(value);});
}

CameraCalibrationResult rejected(std::string reason)
{
  return {std::nullopt, std::move(reason)};
}
}  // namespace

CameraCalibrationResult read_camera_calibration(const sensor_msgs::msg::CameraInfo & info)
{
  const bool finite_d = std::all_of(info.d.begin(), info.d.end(),
      [](double value) {return std::isfinite(value);});
  if (!finite_d) {
    return rejected("Camera distortion coefficients are not finite");
  }
  const bool zero_d = std::all_of(info.d.begin(), info.d.end(),
      [](double value) {return std::abs(value) <= ZERO_DISTORTION;});
  if (zero_d) {
    const auto & p = info.p;
    if (!(p[0] > 0.0 && p[5] > 0.0) || !all_finite(p.data(), p.data() + p.size())) {
      return rejected("Camera projection matrix is invalid");
    }
    return {CameraCalibration{p[0], p[5], p[2], p[6], {}}, ""};
  }
  const auto & model = info.distortion_model;
  const bool plumb_bob = model == "plumb_bob" && (info.d.size() == 4 || info.d.size() == 5);
  const bool rational = model == "rational_polynomial" && info.d.size() == 8;
  if (!plumb_bob && !rational) {
    return rejected(
      "Unsupported camera distortion: model '" + model + "' with " +
      std::to_string(info.d.size()) + " coefficients (need plumb_bob with 4 or 5, or "
      "rational_polynomial with 8)");
  }
  const auto & k = info.k;
  if (!(k[0] > 0.0 && k[4] > 0.0) || !all_finite(k.data(), k.data() + k.size())) {
    return rejected("Camera matrix is invalid");
  }
  return {CameraCalibration{k[0], k[4], k[2], k[5], info.d}, ""};
}
}  // namespace uamc
