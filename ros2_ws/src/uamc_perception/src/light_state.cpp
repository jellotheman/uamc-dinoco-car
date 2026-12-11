#include "light_state.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "opencv2/imgproc.hpp"

namespace uamc::observation
{

const char * to_string(LightColour colour)
{
  switch (colour) {
    case LightColour::Red: return "red";
    case LightColour::Yellow: return "yellow";
    case LightColour::Green: return "green";
    default: return "unknown";
  }
}

namespace
{

// OpenCV hue runs 0-179: red wraps around 0, yellow near 30, green near 60.
LightColour colour_of_hue(int hue)
{
  if (hue <= 10 || hue >= 165) {return LightColour::Red;}
  if (hue >= 18 && hue <= 42) {return LightColour::Yellow;}
  if (hue >= 45 && hue <= 90) {return LightColour::Green;}
  return LightColour::Unknown;
}

int percentile(std::vector<uint8_t> values, double fraction)
{
  if (values.empty()) {return 0;}
  const size_t index = std::min(values.size() - 1,
      static_cast<size_t>(std::floor(fraction * static_cast<double>(values.size()))));
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(index), values.end());
  return values[index];
}

}  // namespace

LightReading read_light_state(const cv::Mat & crop, const LightOptions & options)
{
  LightReading reading;
  try {
    if (crop.empty() || crop.type() != CV_8UC3 || crop.cols < options.min_width_px ||
      crop.rows < options.min_height_px)
    {
      reading.reason = "housing crop too small or not a BGR image";
      return reading;
    }
    cv::Mat hsv;
    cv::cvtColor(crop, hsv, cv::COLOR_BGR2HSV);

    // Three bands, top to bottom: red, yellow, green. Only the central columns count, so the
    // housing's edge and the background beside it stay out of the brightness.
    const int x0 = crop.cols / 5;
    const int x1 = crop.cols - crop.cols / 5;
    std::array<cv::Rect, 3> bands;
    for (int b = 0; b < 3; ++b) {
      const int y0 = crop.rows * b / 3;
      const int y1 = crop.rows * (b + 1) / 3;
      bands[static_cast<size_t>(b)] = cv::Rect(x0, y0, x1 - x0, y1 - y0);
    }
    for (size_t b = 0; b < 3; ++b) {
      std::vector<uint8_t> values;
      for (int y = bands[b].y; y < bands[b].y + bands[b].height; ++y) {
        for (int x = bands[b].x; x < bands[b].x + bands[b].width; ++x) {
          values.push_back(hsv.at<cv::Vec3b>(y, x)[2]);
        }
      }
      reading.peak[b] = percentile(std::move(values), 0.9);
    }

    size_t lit = 0;
    for (size_t b = 1; b < 3; ++b) {
      if (reading.peak[b] > reading.peak[lit]) {lit = b;}
    }
    int runner_up = 0;
    for (size_t b = 0; b < 3; ++b) {
      if (b != lit) {runner_up = std::max(runner_up, reading.peak[b]);}
    }
    if (reading.peak[lit] < options.min_peak) {
      reading.reason = "no lamp bright enough";
      return reading;
    }
    if (reading.peak[lit] - runner_up < options.min_contrast) {
      reading.reason = "no lamp clearly brighter than the others";
      return reading;
    }
    const LightColour by_position = static_cast<LightColour>(lit + 1);

    // The hue of the lit band's coloured pixels (halo or core). A lamp that washes to white
    // leaves only the halo, or nothing; the position then decides alone, for red or yellow only.
    std::array<int, 4> counts{};
    int coloured = 0;
    for (int y = bands[lit].y; y < bands[lit].y + bands[lit].height; ++y) {
      for (int x = bands[lit].x; x < bands[lit].x + bands[lit].width; ++x) {
        const cv::Vec3b p = hsv.at<cv::Vec3b>(y, x);
        if (p[1] >= options.min_saturation && p[2] >= options.min_hue_value) {
          ++coloured;
          ++counts[static_cast<size_t>(colour_of_hue(p[0]))];
        }
      }
    }
    LightColour by_hue = LightColour::Unknown;
    if (coloured >= options.min_hue_pixels) {
      for (size_t c = 1; c < 4; ++c) {
        if (counts[c] >= options.min_hue_pixels &&
          counts[c] >= options.hue_share * coloured)
        {
          by_hue = static_cast<LightColour>(c);
        }
      }
    }
    if (by_hue != LightColour::Unknown && by_hue != by_position) {
      reading.reason = std::string("hue (") + to_string(by_hue) + ") and lamp position (" +
        to_string(by_position) + ") disagree";
      return reading;
    }
    // Position alone may say stop, never go (stage B review M1): a white floor patch or glint in
    // the bottom band is not evidence of a green lamp, and Unknown means hold.
    if (by_hue == LightColour::Unknown && by_position == LightColour::Green) {
      reading.reason = "green by lamp position only, no green hue seen (not trusted)";
      return reading;
    }
    const double contrast = std::min(1.0, (reading.peak[lit] - runner_up) / 255.0);
    reading.state = by_position;
    reading.hue_seen = by_hue != LightColour::Unknown;
    reading.confidence = reading.hue_seen ? std::min(1.0, 0.7 + 0.3 * contrast) :
      std::min(0.7, 0.4 + 0.3 * contrast);
    reading.reason = reading.hue_seen ? "lamp position and hue agree" :
      "lamp position only (no readable hue, glare)";
  } catch (const cv::Exception & e) {
    reading = LightReading{};
    reading.reason = std::string("crop could not be read: ") + e.what();
  }
  return reading;
}

}  // namespace uamc::observation
