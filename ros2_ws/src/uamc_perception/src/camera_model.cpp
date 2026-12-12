#include "camera_model.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>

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
std::optional<std::pair<double, double>> project_to_pixel(
  const CameraCalibration & model, double x, double y, double z)
{
  if (!(z > 0.01)) {
    return std::nullopt;
  }
  const double nx = x / z;
  const double ny = y / z;
  if (model.distortion.empty()) {
    return std::make_pair(model.fx * nx + model.cx, model.fy * ny + model.cy);
  }
  const auto & d = model.distortion;
  const auto at = [&d](size_t i) {return i < d.size() ? d[i] : 0.0;};
  const double r2 = nx * nx + ny * ny;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial = (1.0 + at(0) * r2 + at(1) * r4 + at(4) * r6) /
    (1.0 + at(5) * r2 + at(6) * r4 + at(7) * r6);
  const double dx = nx * radial + 2.0 * at(2) * nx * ny + at(3) * (r2 + 2.0 * nx * nx);
  const double dy = ny * radial + at(2) * (r2 + 2.0 * ny * ny) + 2.0 * at(3) * nx * ny;
  return std::make_pair(model.fx * dx + model.cx, model.fy * dy + model.cy);
}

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

}  // namespace uamc
