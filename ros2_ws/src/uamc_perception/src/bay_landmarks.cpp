#include "bay_landmarks.hpp"

#include <algorithm>
#include <cmath>

#include "opencv2/imgproc.hpp"

namespace uamc::observation
{
namespace
{
constexpr double kCellM = 0.005;
constexpr double kAssociationM = 0.20;
constexpr double kDimensionM = 0.10;
constexpr double kVarianceM2 = 0.05 * 0.05;

// Rectify a small search region, not the whole image. Every grid point samples its calibrated
// image location; the line detector and dimensional checks then work in metres on the floor.
struct PaintRoi
{
  cv::Mat paint;
  cv::Mat visible;
  cv::Point2d origin;

  cv::Point cell(cv::Point2d m) const
  {
    return {cvRound((m.x - origin.x) / kCellM), cvRound((m.y - origin.y) / kCellM)};
  }

  bool in_view(cv::Point2d m) const
  {
    auto p = cell(m);
    return cv::Rect(0, 0, visible.cols, visible.rows).contains(p) && visible.at<uchar>(p);
  }

  bool bright(cv::Point2d m) const
  {
    return in_view(m) && paint.at<uchar>(cell(m));
  }
};

PaintRoi sample_paint(
  const cv::Mat & image, const CameraGeometry & camera, const BayLandmarkRoi & bay, double height)
{
  const cv::Point2d origin(-bay.length_m / 2 - 0.28, -bay.width_m / 2 - 0.28);
  const int cols = static_cast<int>(std::ceil(-2 * origin.x / kCellM)) + 1;
  const int rows = static_cast<int>(std::ceil(-2 * origin.y / kCellM)) + 1;
  PaintRoi roi{cv::Mat::zeros(rows, cols, CV_8U), cv::Mat::zeros(rows, cols, CV_8U), origin};
  const double c = std::cos(bay.yaw_rad), s = std::sin(bay.yaw_rad);
  for (int row = 0; row < rows; ++row) {
    for (int col = 0; col < cols; ++col) {
      const double u = origin.x + col * kCellM, v = origin.y + row * kCellM;
      const auto p = camera.camera_from_body * tf2::Vector3(
        bay.ahead_m + c * u - s * v, bay.left_m + s * u + c * v, -height);
      const auto pixel = project_to_pixel(camera.calibration, p.x(), p.y(), p.z());
      if (!pixel || !(pixel->first >= 2 && pixel->first < image.cols - 2 &&
        pixel->second >= 2 && pixel->second < image.rows - 2))
      {
        continue;
      }
      const auto colour = image.at<cv::Vec3b>(cvRound(pixel->second), cvRound(pixel->first));
      const auto [dark, light] = std::minmax({colour[0], colour[1], colour[2]});
      roi.visible.at<uchar>(row, col) = 255;
      roi.paint.at<uchar>(row, col) = dark >= 165 && light - dark <= 60 ? 255 : 0;
    }
  }
  return roi;
}

struct Line
{
  double slope;
  double intercept;
};

cv::Point2d intersection(const Line & rail, const Line & end)
{
  const double x = (end.intercept + end.slope * rail.intercept) / (1 - end.slope * rail.slope);
  return {x, rail.slope * x + rail.intercept};
}

// Evidence must cover a finite segment, with at least one solid rail. The lane-side rail may
// be dashed (the course uses its dashed edge), but a short isolated fragment is not a rail.
double paint_coverage(const PaintRoi & image, cv::Point2d a, cv::Point2d b)
{
  constexpr int samples = 40;
  int seen = 0;
  for (int i = 0; i < samples; ++i) {
    const auto p = a + (b - a) * (static_cast<double>(i) / (samples - 1));
    if (!image.in_view(p)) {return 0.0;}
    seen += image.bright(p);
  }
  return static_cast<double>(seen) / samples;
}

std::optional<cv::Point2d> fit_bay(const PaintRoi & image, const BayLandmarkRoi & bay)
{
  std::vector<cv::Vec4i> segments;
  cv::HoughLinesP(image.paint, segments, 1, CV_PI / 180, 16, 0.13 / kCellM, 0.08 / kCellM);
  std::vector<Line> rails, ends;
  for (const auto & segment : segments) {
    const auto a = image.origin + kCellM * cv::Point2d(segment[0], segment[1]);
    const auto b = image.origin + kCellM * cv::Point2d(segment[2], segment[3]);
    const auto delta = b - a;
    if (std::abs(delta.x) >= 0.16 && std::abs(delta.y) <= 0.20 * std::abs(delta.x)) {
      const double slope = delta.y / delta.x;
      rails.push_back({slope, a.y - slope * a.x});
    } else if (std::abs(delta.y) >= 0.13 && std::abs(delta.x) <= 0.20 * std::abs(delta.y)) {
      const double slope = delta.x / delta.y;
      ends.push_back({slope, a.x - slope * a.y});
    }
  }

  std::optional<cv::Point2d> best;
  double best_score = 0.0;
  for (size_t i = 0; i < rails.size(); ++i) {
    const auto & rail = rails[i];
    for (size_t j = i + 1; j < rails.size(); ++j) {
      const auto & other = rails[j];
      if (std::abs(rail.slope - other.slope) > 0.12 ||
        std::abs(std::abs(rail.intercept - other.intercept) - bay.width_m) > kDimensionM)
      {
        continue;
      }
      const double slope = (rail.slope + other.slope) / 2;
      const auto forward = cv::Point2d(1.0, slope) * (1.0 / std::hypot(1.0, slope));
      for (const auto & end : ends) {
        if (std::abs(end.slope + slope) > 0.18) {continue;}
        const auto a = intersection(rail, end), b = intersection(other, end);
        if (std::abs(cv::norm(b - a) - bay.width_m) > kDimensionM) {continue;}
        const auto mid = (a + b) * 0.5;
        const double cross = paint_coverage(image, a, b);
        if (cross < 0.75) {continue;}
        for (const double direction : {-1.0, 1.0}) {
          const auto along = forward * (direction * bay.length_m);
          const auto centre = mid + along * 0.5;
          if (cv::norm(centre) > kAssociationM) {continue;}
          const auto far_a = a + along, far_b = b + along;
          const double first = paint_coverage(image, a, far_a);
          const double second = paint_coverage(image, b, far_b);
          // The ROI does not invent a missing end, and a filled white object is not an outline.
          if (std::min(first, second) < 0.38 || std::max(first, second) < 0.80 ||
            paint_coverage(image, mid + along * 0.2, mid + along * 0.8) > 0.20)
          {
            continue;
          }
          if (best && cv::norm(centre - *best) > kDimensionM) {return std::nullopt;}
          const double score = cross + first + second;
          if (score > best_score) {
            best_score = score;
            best = centre;
          }
        }
      }
    }
  }
  return best;
}
}  // namespace

std::optional<BayLandmarkMeasurement> measure_bay_landmarks(
  const cv::Mat & image, const std::optional<CameraGeometry> & camera,
  const std::vector<BayLandmarkRoi> & candidates, double rear_axle_height_m)
{
  if (image.empty() || image.type() != CV_8UC3 || !camera ||
    !std::isfinite(rear_axle_height_m) || rear_axle_height_m < 0.0)
  {
    return std::nullopt;
  }
  std::optional<BayLandmarkMeasurement> match;
  for (const auto & bay : candidates) {
    if (bay.id.empty() || !std::isfinite(bay.ahead_m) || !std::isfinite(bay.left_m) ||
      !std::isfinite(bay.yaw_rad) || !(bay.length_m > 0 && bay.length_m <= 3.0) ||
      !(bay.width_m > 0 && bay.width_m <= 3.0))
    {
      continue;
    }
    const auto centre = fit_bay(sample_paint(image, *camera, bay, rear_axle_height_m), bay);
    if (!centre) {continue;}
    const double c = std::cos(bay.yaw_rad), s = std::sin(bay.yaw_rad);
    const double ahead = bay.ahead_m + c * centre->x - s * centre->y;
    const double left = bay.left_m + s * centre->x + c * centre->y;
    if (ahead <= 0.0) {continue;}
    if (match) {return std::nullopt;}
    match = BayLandmarkMeasurement{bay.id, ahead, left, kVarianceM2};
  }
  return match;
}

}  // namespace uamc::observation
