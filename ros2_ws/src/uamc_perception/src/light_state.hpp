// Traffic-light state from the detected housing crop (T8b, D5): brightness and hue per lamp
// band plus the lamp's position in the housing. One pure function, not detector classes: a
// glaring or auto-exposed lamp confuses a colour classifier but not "the top lamp is the
// brightest thing in the housing". No ROS, no NCNN.
#pragma once

#include <array>
#include <string>

#include "opencv2/core.hpp"

namespace uamc::observation
{

/// Values match uamc_interfaces/SignalState (UNKNOWN 0, RED 1, YELLOW 2, GREEN 3).
enum class LightColour {Unknown = 0, Red = 1, Yellow = 2, Green = 3};

const char * to_string(LightColour colour);

struct LightOptions
{
  int min_width_px = 6;    ///< a crop smaller than this (or min_height_px) is not read
  int min_height_px = 18;
  /// The brightest band must reach this peak value (0-255, HSV V at the 90th percentile of the
  /// band's central columns) and beat the next band by `min_contrast`; otherwise no lamp is
  /// clearly lit and the state is Unknown (dark housing, or two lamps on).
  int min_peak = 110;
  int min_contrast = 50;
  /// Pixels that count as coloured: saturation and value at least these. A lamp that washes to
  /// white keeps a coloured halo at best; with too few coloured pixels the position decides for red or yellow, but never for green
  /// (no hue, no go).
  int min_saturation = 90;
  int min_hue_value = 100;
  int min_hue_pixels = 3;
  double hue_share = 0.7;  ///< share of the coloured pixels the winning hue needs
};

struct LightReading
{
  LightColour state = LightColour::Unknown;
  double confidence = 0.0;      ///< 0 when Unknown
  bool hue_seen = false;        ///< a hue was read in the lit band (and agreed with the position)
  std::array<int, 3> peak{};    ///< band peak value, top to bottom
  std::string reason;
};

/// `crop` is the housing box cut from a BGR image, upright. The lamps are stacked red over
/// yellow over green (the competition toy and the sim head). The state is the lit lamp's
/// position; the hue, when readable, must agree, otherwise the answer is Unknown (which means
/// hold). Never throws.
LightReading read_light_state(const cv::Mat & crop, const LightOptions & options = {});

}  // namespace uamc::observation
