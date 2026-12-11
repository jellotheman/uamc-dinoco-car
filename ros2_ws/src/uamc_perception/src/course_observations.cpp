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

// How wide an edge may be and how far it may be turned. The white detector allows more of both
// (a bar spanning the whole lane between its lines, seen at an angle).
struct EdgeLimits
{
  double max_span_m{MAX_MARK_SPAN_M};
  double max_yaw_rad{MAX_MARK_YAW_RAD};
};

CourseMark fit_edge(
  const std::vector<cv::Point2d> & points, bool allow_endpoint = true, const EdgeLimits & limits = {})
{
  if (points.empty()) {
    return {};
  }
  const double span = points.back().y - points.front().y;
  if (span < MIN_MARK_SPAN_M - 1e-9 || span > limits.max_span_m + 1e-9) {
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
  if (std::abs(yaw) > limits.max_yaw_rad ||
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
        const auto fit = fit_edge(std::vector<cv::Point2d>(begin, end), false, limits);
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
// 70 % of the clear lane: a bar that touches a lane line loses that line's columns to the mask.
constexpr double WHITE_LANE_COVER = 0.70;
// A bar between its lane lines is up to the clear lane wide (0.35 m, with blur); the lane lines
// themselves are masked out of the grid, so a bar that touches them is not a 0.39 m run.
constexpr double WHITE_MAX_EXTENT_M = 0.37;
constexpr double WHITE_MAX_YAW_RAD = 0.45;
// A column that is white in at least this share of the rows in view is a lane line (or the
// dashed centre line); it is set aside before the rows are read.
constexpr double WHITE_LINE_COLUMN_SHARE = 0.5;
constexpr int WHITE_LINE_MIN_ROWS = 40;
// The ground is also read turned by these angles (a car approaching at an angle sees the bar
// slanted, and a grid row then cuts it over only depth / sin(angle)); the smallest turn that
// finds a mark wins. Each step covers about +-6 degrees of error, so 0, 0.2 and 0.4 rad cover
// 20 degrees either side.
constexpr std::array<double, 5> WHITE_TURNS_RAD{0.0, 0.2, -0.2, 0.4, -0.4};
// A leading band is a stop line standing before a crosswalk, not its first stripe, when its depth
// or its gap to the next band differs this much from the stripes (grid steps are 1 cm).
constexpr double WHITE_LEAD_DEPTH_DIFF_M = 0.02;
constexpr double WHITE_LEAD_GAP_DIFF_M = 0.03;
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

  // The grid is laid on the ground turned by `turn` radians about the base_link origin: its rows
  // run along a bar that is slanted by `turn`. Cells outside the view are Unseen.
  WhiteGrid(const cv::Mat & bgr, const GroundProjection & projection, int minimum, double turn)
  : cos_(std::cos(turn)), sin_(std::sin(turn))
  {
    for (int row = 0; row < ROWS; ++row) {
      for (int column = 0; column < COLUMNS; ++column) {
        const auto point = ground(row, column);
        const auto pixel = projection.pixel(bgr, point.x, point.y);
        cells_[row][column] = !pixel ? Cell::Unseen :
          is_white(bgr.at<cv::Vec3b>(*pixel), minimum) ? Cell::White : Cell::Dark;
      }
    }
    mask_lane_lines();
  }

  Cell at(int row, int column) const {return cells_[row][column];}
  // Where a cell is on the ground in base_link: forward in x, left in y.
  cv::Point2d ground(int row, int column) const
  {
    const double f = (row + GRID_ROW_FIRST) * GRID_STEP_M;
    const double l = (column + GRID_COL_FIRST) * GRID_STEP_M;
    return {f * cos_ - l * sin_, f * sin_ + l * cos_};
  }

private:
  // Lane lines run the length of the grid when it is turned with the car, so a column that is
  // white over half the rows in view is a line: it is set aside, and a bar that touches the lines
  // (or is blurred into them) is then only as wide as the lane between them.
  void mask_lane_lines()
  {
    std::array<bool, COLUMNS> line{};
    for (int column = 0; column < COLUMNS; ++column) {
      int seen = 0;
      int white = 0;
      for (int row = 0; row < ROWS; ++row) {
        seen += cells_[row][column] != Cell::Unseen;
        white += cells_[row][column] == Cell::White;
      }
      line[column] = seen >= WHITE_LINE_MIN_ROWS && white >= WHITE_LINE_COLUMN_SHARE * seen;
    }
    for (int column = 0; column < COLUMNS; ++column) {
      if (!line[column]) {
        continue;
      }
      for (int row = 0; row < ROWS; ++row) {
        if (cells_[row][column] == Cell::White) {
          cells_[row][column] = Cell::Dark;
        }
      }
    }
  }

  double cos_;
  double sin_;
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
        const auto point = grid.ground(row, column);
        points.emplace_back(point.x, point.y);
        break;
      }
    }
  }
  const double columns = band.last_column - band.first_column + 1;
  if (points.size() < WHITE_MIN_FILL * columns) {
    return {};
  }
  return fit_edge(points, true, {WHITE_MAX_EXTENT_M + 0.02, WHITE_MAX_YAW_RAD});
}

// Whether the first band of a group of at least four is not one of its stripes: its depth or
// its gap to the next band differs from the others'.
bool lead_is_apart(const std::vector<Band> & bands, std::size_t begin, std::size_t end)
{
  std::vector<double> depths;
  std::vector<double> gaps;
  for (std::size_t i = begin + 1; i < end; ++i) {
    depths.push_back((bands[i].last_row - bands[i].first_row + 1) * GRID_STEP_M);
    if (i + 1 < end) {
      gaps.push_back((bands[i + 1].first_row - bands[i].last_row - 1) * GRID_STEP_M);
    }
  }
  const auto median = [](std::vector<double> values) {
      std::sort(values.begin(), values.end());
      return values[values.size() / 2];
    };
  const double lead_depth = (bands[begin].last_row - bands[begin].first_row + 1) * GRID_STEP_M;
  const double lead_gap = (bands[begin + 1].first_row - bands[begin].last_row - 1) * GRID_STEP_M;
  return std::abs(lead_depth - median(depths)) >= WHITE_LEAD_DEPTH_DIFF_M - 1e-9 ||
         std::abs(lead_gap - median(gaps)) >= WHITE_LEAD_GAP_DIFF_M - 1e-9;
}

// A mark whose edge could not be fitted is no mark: a later turn may still find it.
void keep(std::optional<CourseMark> & slot, const CourseMark & mark)
{
  if (mark.observed) {
    slot = mark;
  }
}

// One reading of the ground turned by `turn`; fills only the marks it finds.
void observe_white_marks_turned(
  const cv::Mat & bgr, const GroundProjection & projection, int minimum, double turn,
  std::optional<CourseMark> & stop, std::optional<CourseMark> & crosswalk)
{
  const WhiteGrid grid(bgr, projection, minimum, turn);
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
        keep(stop, white_edge(grid, bands[begin]));
      }
    } else if (count >= static_cast<std::size_t>(WHITE_STRIPES_MIN)) {
      const auto regular = [&bands](std::size_t from, std::size_t to) {
          double smallest = 1e9;
          double largest = 0.0;
          for (std::size_t i = from + 1; i < to; ++i) {
            const double pitch = bands[i].first_row - bands[i - 1].first_row;
            smallest = std::min(smallest, pitch);
            largest = std::max(largest, pitch);
          }
          return largest <= WHITE_PITCH_RATIO_MAX * smallest;
        };
      std::size_t first_stripe = begin;
      if (count >= 4 && lead_is_apart(bands, begin, end)) {
        // A stop line standing close before a crosswalk joined its group: it is the lead band.
        if (!stop && regular(begin + 1, end)) {
          keep(stop, white_edge(grid, bands[begin]));
          first_stripe = begin + 1;
        }
      }
      if (!crosswalk && regular(first_stripe, end)) {
        keep(crosswalk, white_edge(grid, bands[first_stripe]));
      }
    }
    begin = end;
  }
}

void observe_white_marks(
  const cv::Mat & bgr, const GroundProjection & projection, int minimum, CourseMarkings & result)
{
  std::optional<CourseMark> stop;
  std::optional<CourseMark> crosswalk;
  for (const double turn : WHITE_TURNS_RAD) {
    observe_white_marks_turned(bgr, projection, minimum, turn, stop, crosswalk);
    if (stop && crosswalk) {
      break;
    }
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

MarkConfirmation::MarkConfirmation(observation::VoteRule rule)
: voter_(rule)
{
}

void MarkConfirmation::reset() {voter_.reset();}

CourseMarkings MarkConfirmation::confirm(const CourseMarkings & marks)
{
  std::vector<observation::Hit> hits;
  if (marks.stop_line.observed) {hits.push_back({"stop_line", 1.0, 0});}
  if (marks.crosswalk.observed) {hits.push_back({"crosswalk", 1.0, 1});}
  CourseMarkings out = marks;
  out.stop_line.observed = out.crosswalk.observed = false;
  for (const auto & vote : voter_.push(hits)) {
    if (!vote.confirmed || !vote.present) {continue;}
    if (vote.key == "stop_line") {out.stop_line = marks.stop_line;}
    if (vote.key == "crosswalk") {out.crosswalk = marks.crosswalk;}
  }
  return out;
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
