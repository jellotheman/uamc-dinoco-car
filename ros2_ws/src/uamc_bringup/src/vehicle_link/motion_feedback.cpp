#include "motion_feedback.hpp"

#include <cmath>

namespace uamc::vehicle_link
{

MotionFeedbackSample motion_feedback_from_wheel(
  const sensor_bridge::WheelEncoderOutput & wheel,
  const sensor_bridge::WheelTwistOutput * twist)
{
  using sensor_bridge::WheelState;
  switch (wheel.state) {
    case WheelState::Valid:
      break;
    case WheelState::Baseline:
      return {false, 0.0, "Wheel encoder is re-baselining (state B)"};
    case WheelState::MissingMagnet:
      return {false, 0.0, "Wheel encoder magnet not detected (state M)"};
    case WheelState::Error:
      return {false, 0.0, "Wheel encoder read error (state E)"};
  }
  if (!wheel.rate_valid || twist == nullptr) {
    return {false, 0.0, "Wheel encoder rate not continuous (frame gap)"};
  }
  if (!std::isfinite(twist->linear_x_mps)) {
    return {false, 0.0, "Wheel encoder speed not finite"};
  }
  // fabs maps -0.0 to +0.0: a standstill is exactly zero, with no sign.
  return {true, std::fabs(twist->linear_x_mps), "Wheel encoder speed"};
}

}  // namespace uamc::vehicle_link
