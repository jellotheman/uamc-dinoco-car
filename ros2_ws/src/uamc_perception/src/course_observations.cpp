#include "course_observations.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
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

// OpenCV's distortion model on normalized image coordinates (the same model cv::projectPoints
// applies): radial k1 k2 k3 over a rational k4 k5 k6, and tangential p1 p2.
std::pair<double, double> distort(const std::vector<double> & d, double x, double y)
{
  const auto at = [&d](size_t i) {return i < d.size() ? d[i] : 0.0;};
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial = (1.0 + at(0) * r2 + at(1) * r4 + at(4) * r6) /
    (1.0 + at(5) * r2 + at(6) * r4 + at(7) * r6);
  return {
    x * radial + 2.0 * at(2) * x * y + at(3) * (r2 + 2.0 * x * x),
    y * radial + at(2) * (r2 + 2.0 * y * y) + 2.0 * at(3) * x * y};
}

// White paint (D6). The ground is sampled on the same 1 cm grid as the colour scan, further out.
// A grid row is "wide" when its white, once lane lines and dashes (runs under 5 cm) are set
// aside, reaches across most of the lane (a stop line, or a crosswalk stripe, possibly with a
// gap where something stands on it). Consecutive wide rows are a band; an isolated band is a stop
// line and a regular run of two or more bands is a crosswalk. Everything else white (lane lines,
// a dashed centre line, a patch that does not span the lane, glare) is no event.
constexpr int GRID_ROW_FIRST = 40;
constexpr int GRID_ROW_LAST = 150;
constexpr int GRID_COL_FIRST = -36;
constexpr int GRID_COL_LAST = 36;
constexpr double WHITE_LANE_CLEAR_M = 0.35;
constexpr double WHITE_LANE_COVER = 0.75;
constexpr double WHITE_MAX_EXTENT_M = 0.34;
constexpr double WHITE_MIN_RUN_M = 0.05;
// The share of the row's extent that must be white: a doll or a car standing on a crosswalk hides
// the middle of the stripes behind it, so a stripe can be little more than its two ends.
constexpr double WHITE_MIN_FILL = 0.20;
constexpr double WHITE_BAND_MIN_M = 0.02;
constexpr double WHITE_BAND_MAX_M = 0.10;
constexpr double WHITE_GAP_MIN_M = 0.02;
constexpr double WHITE_GAP_MAX_M = 0.12;
constexpr int WHITE_STRIPES_MIN = 2;
// A lone band is a stop line only if no other chunky white (a stripe, even a hidden one) lies
// within this distance either side: a crosswalk stripe whose neighbour is hard to see must not
// pass for a stop line, and a stop line that is mis-reported for one frame stops the mission.
constexpr double WHITE_ISOLATION_M = 0.15;
// ... but the first 4 cm beside the band are the slanted ends of a bar seen at a small angle.
constexpr double WHITE_ISOLATION_SLACK_M = 0.04;
constexpr double WHITE_CHUNK_M = 0.10;
constexpr double WHITE_PITCH_RATIO_MAX = 1.4;
constexpr int WHITE_EDGE_WINDOW_ROWS = 10;

enum class Cell : uint8_t {Unseen, Dark, White};

bool is_white(const cv::Vec3b & bgr, int minimum)
{
  const int low = std::min({bgr[0], bgr[1], bgr[2]});
  const int high = std::max({bgr[0], bgr[1], bgr[2]});
  return low >= minimum && high - low <= 50;
}

class WhiteGrid
{
public:
  static constexpr int ROWS = GRID_ROW_LAST - GRID_ROW_FIRST + 1;
  static constexpr int COLUMNS = GRID_COL_LAST - GRID_COL_FIRST + 1;

  WhiteGrid(const cv::Mat & bgr, const GroundProjection & projection, int minimum)
  {
    for (int row = 0; row < ROWS; ++row) {
      for (int column = 0; column < COLUMNS; ++column) {
        const auto pixel = projection.pixel(
          bgr, forward(row), (column + GRID_COL_FIRST) * GRID_STEP_M);
        cells_[row][column] = !pixel ? Cell::Unseen :
          is_white(bgr.at<cv::Vec3b>(*pixel), minimum) ? Cell::White : Cell::Dark;
      }
    }
  }

  Cell at(int row, int column) const {return cells_[row][column];}
  static double forward(int row) {return (row + GRID_ROW_FIRST) * GRID_STEP_M;}
  static double left(int column) {return (column + GRID_COL_FIRST) * GRID_STEP_M;}

private:
  Cell cells_[ROWS][COLUMNS];
};

struct Band
{
  int first_row{};
  int last_row{};
  int first_column{};
  int last_column{};
  bool complete{};
};

// The extent of the white that spans the lane in a row, if it does: its first and last column.
std::optional<std::pair<int, int>> wide_run(const WhiteGrid & grid, int row)
{
  const int min_run = static_cast<int>(std::lround(WHITE_MIN_RUN_M / GRID_STEP_M));
  int first = -1;
  int last = -1;
  int white = 0;
  int begin = -1;
  for (int column = 0; column <= WhiteGrid::COLUMNS; ++column) {
    const bool is_white_cell = column < WhiteGrid::COLUMNS && grid.at(row, column) == Cell::White;
    if (is_white_cell && begin < 0) {
      begin = column;
    } else if (!is_white_cell && begin >= 0) {
      if (column - begin >= min_run) {
        first = first < 0 ? begin : first;
        last = column - 1;
        white += column - begin;
      }
      begin = -1;
    }
  }
  if (first < 0) {
    return std::nullopt;
  }
  const int extent = last - first + 1;
  const int minimum = static_cast<int>(std::ceil(WHITE_LANE_COVER * WHITE_LANE_CLEAR_M / GRID_STEP_M - 1e-9));
  const int maximum = static_cast<int>(std::floor(WHITE_MAX_EXTENT_M / GRID_STEP_M + 1e-9));
  if (extent < minimum || extent > maximum || white < WHITE_MIN_FILL * extent) {
    return std::nullopt;
  }
  return std::make_pair(first, last);
}

// White in runs of at least 5 cm, together at least 10 cm across, in a row: lane lines and
// dashes are narrower, a stripe is wider, a stripe with something standing on it still counts.
bool has_chunky_white(const WhiteGrid & grid, int row)
{
  const int min_run = static_cast<int>(std::lround(WHITE_MIN_RUN_M / GRID_STEP_M));
  const int needed = static_cast<int>(std::lround(WHITE_CHUNK_M / GRID_STEP_M));
  int total = 0;
  int begin = -1;
  for (int column = 0; column <= WhiteGrid::COLUMNS; ++column) {
    const bool white = column < WhiteGrid::COLUMNS && grid.at(row, column) == Cell::White;
    if (white && begin < 0) {
      begin = column;
    } else if (!white && begin >= 0) {
      total += column - begin >= min_run ? column - begin : 0;
      begin = -1;
    }
  }
  return total >= needed;
}

bool isolated(const WhiteGrid & grid, const Band & band)
{
  const int reach = static_cast<int>(std::lround(WHITE_ISOLATION_M / GRID_STEP_M));
  const int slack = static_cast<int>(std::lround(WHITE_ISOLATION_SLACK_M / GRID_STEP_M));
  for (int offset = slack; offset <= reach; ++offset) {
    for (const int row : {band.first_row - offset, band.last_row + offset}) {
      if (row >= 0 && row < WhiteGrid::ROWS && has_chunky_white(grid, row)) {
        return false;
      }
    }
  }
  return true;
}

std::vector<Band> find_bands(const WhiteGrid & grid)
{
  std::vector<Band> bands;
  std::vector<std::optional<std::pair<int, int>>> runs;
  for (int row = 0; row < WhiteGrid::ROWS; ++row) {
    runs.push_back(wide_run(grid, row));
  }
  for (int row = 0; row < WhiteGrid::ROWS; ++row) {
    if (!runs[row] || (row > 0 && runs[row - 1])) {
      continue;
    }
    Band band{row, row, runs[row]->first, runs[row]->second, true};
    while (band.last_row + 1 < WhiteGrid::ROWS && runs[band.last_row + 1]) {
      ++band.last_row;
      band.first_column = std::min(band.first_column, runs[band.last_row]->first);
      band.last_column = std::max(band.last_column, runs[band.last_row]->second);
    }
    // The ground before the near edge and after the far edge must be in view, or the band is cut.
    const int middle = (runs[row]->first + runs[row]->second) / 2;
    const bool near_seen = row > 0 && grid.at(row - 1, middle) != Cell::Unseen;
    const bool far_seen = band.last_row + 1 < WhiteGrid::ROWS &&
      grid.at(band.last_row + 1, middle) != Cell::Unseen;
    band.complete = near_seen && far_seen;
    if (!near_seen) {
      row = band.last_row;
      continue;
    }
    bands.push_back(band);
    row = band.last_row;
  }
  return bands;
}

// The near edge of a band, one point per column of its run, forward then left.
CourseMark white_edge(const WhiteGrid & grid, const Band & band)
{
  std::vector<cv::Point2d> points;
  for (int column = band.first_column; column <= band.last_column; ++column) {
    const int from = std::max(1, band.first_row - WHITE_EDGE_WINDOW_ROWS);
    const int to = std::min(WhiteGrid::ROWS - 1, band.first_row + WHITE_EDGE_WINDOW_ROWS);
    for (int row = from; row <= to; ++row) {
      if (grid.at(row, column) == Cell::White && grid.at(row - 1, column) == Cell::Dark) {
        points.emplace_back(WhiteGrid::forward(row), WhiteGrid::left(column));
        break;
      }
    }
  }
  const double columns = band.last_column - band.first_column + 1;
  if (points.size() < WHITE_MIN_FILL * columns) {
    return {};
  }
  return fit_edge(points);
}

void observe_white_marks(
  const cv::Mat & bgr, const GroundProjection & projection, int minimum, CourseMarkings & result)
{
  const WhiteGrid grid(bgr, projection, minimum);
  std::vector<Band> bands;
  for (const auto & band : find_bands(grid)) {
    const double depth = (band.last_row - band.first_row + 1) * GRID_STEP_M;
    if (band.complete && depth >= WHITE_BAND_MIN_M - 1e-9 && depth <= WHITE_BAND_MAX_M + 1e-9) {
      bands.push_back(band);
    }
  }
  const int gap_min = static_cast<int>(std::lround(WHITE_GAP_MIN_M / GRID_STEP_M));
  const int gap_max = static_cast<int>(std::lround(WHITE_GAP_MAX_M / GRID_STEP_M));
  const int isolation_rows = static_cast<int>(std::lround(WHITE_ISOLATION_M / GRID_STEP_M));
  std::optional<CourseMark> stop;
  std::optional<CourseMark> crosswalk;
  for (std::size_t begin = 0; begin < bands.size();) {
    std::size_t end = begin + 1;
    while (end < bands.size()) {
      const int gap = bands[end].first_row - bands[end - 1].last_row - 1;
      if (gap < gap_min || gap > gap_max) {
        break;
      }
      ++end;
    }
    const std::size_t count = end - begin;
    // Whether anything could follow the group within a stripe gap: if that ground is past the
    // grid the group may be the start of a longer one, so a short group is not decided.
    const bool decided = bands[end - 1].last_row + 1 + isolation_rows < WhiteGrid::ROWS;
    if (count == 1 && decided) {
      if (!stop && isolated(grid, bands[begin])) {
        stop = white_edge(grid, bands[begin]);
      }
    } else if (count >= static_cast<std::size_t>(WHITE_STRIPES_MIN)) {
      double smallest = 1e9;
      double largest = 0.0;
      for (std::size_t i = begin + 1; i < end; ++i) {
        const double pitch = bands[i].first_row - bands[i - 1].first_row;
        smallest = std::min(smallest, pitch);
        largest = std::max(largest, pitch);
      }
      if (!crosswalk && largest <= WHITE_PITCH_RATIO_MAX * smallest) {
        crosswalk = white_edge(grid, bands[begin]);
      }
    }
    begin = end;
  }
  if (stop) {
    result.stop_line = *stop;
  }
  if (crosswalk) {
    result.crosswalk = *crosswalk;
  }
}
}  // namespace

std::optional<cv::Point> GroundProjection::pixel(
  const cv::Mat & image, double forward, double left) const
{
  const auto camera = camera_from_body * tf2::Vector3(forward, left, -rear_axle_height_m);
  if (!(camera.z() > 0.01)) {
    return std::nullopt;
  }
  double col;
  double row;
  if (distortion.empty()) {
    col = fx * camera.x() / camera.z() + cx;
    row = fy * camera.y() / camera.z() + cy;
  } else {
    const auto distorted = distort(distortion, camera.x() / camera.z(), camera.y() / camera.z());
    col = fx * distorted.first + cx;
    row = fy * distorted.second + cy;
  }
  // Bound the unrounded projection before converting to integral pixel coordinates.
  if (!(col > -0.5 && col < image.cols - 0.5 && row > -0.5 && row < image.rows - 0.5)) {
    return std::nullopt;
  }
  return cv::Point(static_cast<int>(std::lround(col)), static_cast<int>(std::lround(row)));
}

CourseMarkings observe_course_markings(
  const cv::Mat & bgr, const GroundProjection & projection, const MarkOptions & options)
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
  result.finish = fit_edge(candidates[2]);
  if (options.paint == MarkPaint::White) {
    observe_white_marks(bgr, projection, options.white_min_level, result);
  } else {
    result.stop_line = fit_edge(candidates[0]);
    result.crosswalk = fit_edge(candidates[1]);
  }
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
