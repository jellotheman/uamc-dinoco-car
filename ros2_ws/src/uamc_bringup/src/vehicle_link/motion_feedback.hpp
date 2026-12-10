#pragma once

#include <string>

#include "sensor_bridge_core.hpp"

namespace uamc::vehicle_link
{

/// What one wheel frame says about motion, in the terms of IF-FEEDBACK (`MotionFeedback`).
struct MotionFeedbackSample
{
  bool valid{false};
  /// Magnitude in m/s; 0 and meaningless when `valid` is false.
  double speed_mps{0.0};
  std::string reason;
};

/// Encoder-only motion measurement (never the EKF): a frame is measured motion only when it is
/// a tracking ('V') sample with a continuous rate, and then the speed is the very value
/// /wheel/twist carries (`twist`, the twist of the same frame, or null when the frame had no
/// continuous rate), as a magnitude because the authority wants a speed of at least zero.
/// Every other frame (baseline, sensor error, missing magnet, a rate broken by a gap or a
/// skipped sequence) is unknown, not zero.
MotionFeedbackSample motion_feedback_from_wheel(
  const sensor_bridge::WheelEncoderOutput & wheel,
  const sensor_bridge::WheelTwistOutput * twist);

}  // namespace uamc::vehicle_link
