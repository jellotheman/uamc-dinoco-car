#include "odom_error.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace uamc::bringup
{

bool OdomErrorParameters::active() const
{
  return speed_scale != 1.0 || curvature_speed_shortfall != 0.0 || yaw_rate_scale != 1.0 ||
         yaw_rate_bias_rps != 0.0;
}

void OdomErrorParameters::validate() const
{
  const auto finite = [](double value, const char * name) {
      if (!std::isfinite(value)) {
        throw std::invalid_argument(std::string(name) + " must be finite");
      }
    };
  finite(speed_scale, "speed_scale");
  finite(curvature_speed_shortfall, "curvature_speed_shortfall");
  finite(shortfall_curvature_gain, "shortfall_curvature_gain");
  finite(yaw_rate_scale, "yaw_rate_scale");
  finite(yaw_rate_bias_rps, "yaw_rate_bias_rps");
  if (speed_scale <= 0.0) {throw std::invalid_argument("speed_scale must be positive");}
  if (yaw_rate_scale <= 0.0) {throw std::invalid_argument("yaw_rate_scale must be positive");}
  if (curvature_speed_shortfall < 0.0 || curvature_speed_shortfall >= 1.0) {
    throw std::invalid_argument("curvature_speed_shortfall must be in [0, 1)");
  }
  if (shortfall_curvature_gain < 0.0) {
    throw std::invalid_argument("shortfall_curvature_gain must not be negative");
  }
}

OdomDeadReckoner::OdomDeadReckoner(const OdomErrorParameters & parameters)
: parameters_(parameters)
{
  parameters_.validate();
}

OdometrySample OdomDeadReckoner::step(const OdometrySample & measured, double stamp_s)
{
  const double speed = measured.twist[0];
  const double yaw_rate = measured.twist[5];
  const double curvature = std::abs(speed) > 1e-6 ? yaw_rate / speed : 0.0;
  const double shortfall = parameters_.curvature_speed_shortfall *
    std::min(1.0, std::abs(curvature) * parameters_.shortfall_curvature_gain);
  const double speed_out = speed * parameters_.speed_scale * (1.0 - shortfall);
  const double yaw_rate_out = yaw_rate * parameters_.yaw_rate_scale + parameters_.yaw_rate_bias_rps;

  if (last_stamp_s_) {
    const double dt = stamp_s - *last_stamp_s_;
    if (dt > 0.0) {
      const double heading = yaw_ + 0.5 * yaw_rate_out * dt;
      x_ += speed_out * std::cos(heading) * dt;
      y_ += speed_out * std::sin(heading) * dt;
      yaw_ = std::remainder(yaw_ + yaw_rate_out * dt, 2.0 * M_PI);
      last_stamp_s_ = stamp_s;
    }
  } else {
    last_stamp_s_ = stamp_s;
  }

  OdometrySample result = measured;
  result.x = x_;
  result.y = y_;
  result.yaw = yaw_;
  result.twist[0] = speed_out;
  result.twist[5] = yaw_rate_out;
  return result;
}

}  // namespace uamc::bringup
