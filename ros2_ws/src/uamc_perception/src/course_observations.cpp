#include "course_observations.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace uamc
{
namespace
{
constexpr double GRID_STEP_M = 0.01;
constexpr double MIN_MARK_SPAN_M = 0.22;
constexpr double MAX_MARK_SPAN_M = 0.33;
constexpr double MAX_MARK_RESIDUAL_M = 0.015;
constexpr double MAX_MARK_YAW_RAD = 0.35;
constexpr double MARK_EDGE_PADDING_M = 0.04;

enum class Paint {Blue, Green, Magenta, Other};

Paint classify(const cv::Vec3b & bgr)
{
  const auto [blue, green, red] = std::array<int, 3>{bgr[0], bgr[1], bgr[2]};
  if (blue >= 60 && blue - std::max(green, red) >= 35) {
    return Paint::Blue;
  }
  if (green >= 60 && green - std::max(blue, red) >= 35) {
    return Paint::Green;
  }
  const int magenta = std::min(blue, red);
  if (magenta >= 60 && magenta - green >= 35) {
    return Paint::Magenta;
  }
  return Paint::Other;
}

CourseMark fit_edge(const std::vector<cv::Point2d> & points, bool allow_endpoint = true)
{
  if (points.empty()) {
    return {};
  }
  const double span = points.back().y - points.front().y;
  if (span < MIN_MARK_SPAN_M - 1e-9 || span > MAX_MARK_SPAN_M + 1e-9) {
    return {};
  }
  cv::Point2d mean;
  for (const auto & point : points) {
    mean += point;
  }
  mean *= 1.0 / points.size();
  double covariance = 0.0;
  double lateral_variance = 0.0;
  for (const auto & point : points) {
    covariance += (point.x - mean.x) * (point.y - mean.y);
    lateral_variance += (point.y - mean.y) * (point.y - mean.y);
  }
  const double slope = covariance / lateral_variance;
  const double yaw = -std::atan(slope);
  if (std::abs(yaw) > MAX_MARK_YAW_RAD ||
    std::any_of(points.begin(), points.end(), [&](const auto & point) {
      return std::abs(point.x - mean.x - slope * (point.y - mean.y)) > MAX_MARK_RESIDUAL_M;
    }))
  {
    // A single farther endpoint may be a broken leading-edge sample. Only
    // retry when every lateral grid column, including that endpoint, supports
    // the same continuous edge; never discard a closer hazard cue.
    const bool contiguous = std::adjacent_find(
      points.begin(), points.end(), [](const auto & a, const auto & b) {
        return b.y - a.y > GRID_STEP_M + 1e-9;
      }) == points.end();
    if (allow_endpoint && contiguous && points.size() > 2) {
      for (const bool first : {true, false}) {
        const auto & endpoint = first ? points.front() : points.back();
        const auto begin = points.begin() + (first ? 1 : 0);
        const auto end = points.end() - (first ? 0 : 1);
        const auto fit = fit_edge(std::vector<cv::Point2d>(begin, end), false);
        if (fit.observed) {
          const double expected = fit.distance_m -
            std::tan(fit.yaw_rad) * (endpoint.y - fit.lateral_m);
          if (endpoint.x - expected >= MAX_MARK_RESIDUAL_M - 1e-9) {
            return fit;
          }
        }
      }
    }
    return {};
  }
  const double center = (points.front().y + points.back().y) / 2.0;
  return {true, mean.x + slope * (center - mean.y), center, yaw};
}
}  // namespace

std::optional<cv::Point> GroundProjection::pixel(
  const cv::Mat & image, double forward, double left) const
{
  const auto camera = camera_from_body * tf2::Vector3(forward, left, -rear_axle_height_m);
  if (!(camera.z() > 0.01)) {
    return std::nullopt;
  }
  const double col = fx * camera.x() / camera.z() + cx;
  const double row = fy * camera.y() / camera.z() + cy;
  // Bound the unrounded projection before converting to integral pixel coordinates.
  if (!(col > -0.5 && col < image.cols - 0.5 && row > -0.5 && row < image.rows - 0.5)) {
    return std::nullopt;
  }
  return cv::Point(static_cast<int>(std::lround(col)), static_cast<int>(std::lround(row)));
}

CourseMarkings observe_course_markings(const cv::Mat & bgr, const GroundProjection & projection)
{
  CourseMarkings result;
  if (bgr.empty() || bgr.type() != CV_8UC3 ||
    !projection.pixel(bgr, 0.60, -0.12) || !projection.pixel(bgr, 0.60, 0.12) ||
    !projection.pixel(bgr, 1.10, -0.12) || !projection.pixel(bgr, 1.10, 0.12))
  {
    return result;
  }
  result.valid = true;

  std::array<std::vector<cv::Point2d>, 3> candidates;
  for (int column = -36; column <= 36; ++column) {
    const double left = column * GRID_STEP_M;
    std::array<bool, 3> recorded{};
    Paint previous = Paint::Other;
    bool previous_visible = false;
    std::optional<double> start;
    for (int row = 40; row <= 140; ++row) {
      const double forward = row * GRID_STEP_M;
      const auto pixel = projection.pixel(bgr, forward, left);
      const Paint paint = pixel ? classify(bgr.at<cv::Vec3b>(*pixel)) : Paint::Other;
      if (paint != previous) {
        // Only use the near edge if the preceding ground cell was visible.
        start = pixel && previous_visible && paint != Paint::Other ?
          std::optional<double>(forward) : std::nullopt;
      } else if (start && forward - *start >= 0.02 - 1e-9) {
        const auto index = static_cast<std::size_t>(paint);
        if (!recorded[index]) {
          candidates[index].emplace_back(*start, left);
          recorded[index] = true;
        }
        start.reset();
      }
      previous = paint;
      previous_visible = pixel.has_value();
    }
  }
  result.stop_line = fit_edge(candidates[0]);
  result.crosswalk = fit_edge(candidates[1]);
  result.finish = fit_edge(candidates[2]);
  return result;
}

bool course_pair_matches(const Time & camera_stamp, const Time & scan_stamp, double max_skew_s)
{
  const auto camera_ns = stamp_ns(camera_stamp);
  const auto scan_ns = stamp_ns(scan_stamp);
  return camera_ns > 0 && scan_ns > 0 && std::isfinite(max_skew_s) && max_skew_s >= 0.0 &&
         std::abs(camera_ns - scan_ns) <= max_skew_s * 1e9;
}

uamc_assessment::CoverageResult observe_course_region(
  const Scan & scan, const ScanTransform & frame_from_scan, const CourseMark & mark,
  double length_m, double width_m, double translation_m, double rotation_rad)
{
  if (!mark.observed) {
    return {uamc_assessment::Coverage::Unknown, "Conflict-region mark has not been observed"};
  }
  const double half_length = length_m / 2.0;
  const double half_width = width_m / 2.0;
  const double outer_radius = std::hypot(mark.distance_m, mark.lateral_m) + length_m + half_width;
  const double padding = MARK_EDGE_PADDING_M + translation_m + outer_radius * rotation_rad;
  return uamc_assessment::assess_conflict_region(scan, frame_from_scan, {
    mark.distance_m + half_length * std::cos(mark.yaw_rad),
    mark.lateral_m + half_length * std::sin(mark.yaw_rad),
    mark.yaw_rad, half_length + padding, half_width + padding
  });
}
}  // namespace uamc
