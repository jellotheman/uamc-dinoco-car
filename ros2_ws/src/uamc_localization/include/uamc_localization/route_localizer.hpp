#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "uamc_course/lane_spans.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"

namespace uamc_localization
{

/// Tunables of the estimator. Every bound is provisional until the supervised route drive (C4).
struct LocalizerConfig
{
  /// 1-sigma of the declared start position along the route, metres (the car is placed by hand).
  double start_sigma_m = 0.05;
  /// Odometry scale error as a fraction of the distance travelled (A4 measured up to 4.6 %).
  /// The uncertainty after a correction grows as `odom_scale_sigma * distance`.
  double odom_scale_sigma = 0.05;
  /// A snap is rejected when |innovation| exceeds clamp(gate_sigmas * sqrt(P + R), min, max).
  double gate_sigmas = 4.0;
  double min_gate_m = 0.30;
  double max_gate_m = 1.50;
  /// Used when an event states no measurement variance.
  double default_ahead_sigma_m = 0.05;
  // Added (in quadrature) to the range sigma of a landmark beside the lane (sign, bay).
  double beside_lane_sigma_m = 0.25;
  /// A landmark seen ahead (not crossed) is ignored when the route turns more than this between the
  /// estimate and the landmark (sum of |curvature| ds): its straight distance is not a route distance.
  double max_sighting_turn_rad = 0.35;
  /// A correction never claims more certainty than this (1-sigma, metres).
  double min_sigma_m = 0.01;
  /// `d` and heading error from a landmark or the declared start stay valid for this much travel.
  double lateral_valid_travel_m = 1.0;
  /// Travel without an accepted snap after which the status is DEAD_RECKONING.
  double dead_reckoning_after_m = 10.0;
  /// This many rejected snaps in a row (or one before any accepted snap) make the status LOST.
  int lost_after_rejections = 3;
  /// The declared start must lie within this distance of the route and within `start_yaw_tolerance_rad`
  /// of its heading, or the start is refused.
  double max_start_offset_m = 0.15;
  double start_yaw_tolerance_rad = 0.6;
  /// How far back an event's stamp may reach into the odometry history.
  double history_s = 5.0;
  /// The published `map` <- `odom` blends to an accepted snap's new value over this much odometry
  /// travel (D3: 0.3 to 0.5 m). 0 steps it at the snap. Only the transform is smoothed: the route
  /// estimate (`s`, `d`, `psi`) changes at once.
  double correction_blend_m = 0.4;
  /// A lane offset is used only up to these bounds, this old against the newest odometry, and at
  /// most once per `lane_every_m` of travel (B8, sim, provisional).
  double lane_max_offset_m = 0.15;
  double lane_max_heading_rad = 0.35;
  double lane_max_age_s = 0.25;
  double lane_every_m = 0.10;
};

/// The car's sideways offset (left positive) and heading error from the lane centre, measured by
/// the lane camera, at `stamp_ns` (B8, S-8).
struct LaneOffset
{
  std::int64_t stamp_ns = 0;
  double d_m = 0.0;
  double psi_rad = 0.0;
};

/// The lane centre in `base_link` (x forward, y left) as a lane offset: a least-squares straight
/// line through the points with 0 < x <= 0.8 m; empty with fewer than 5 such points.
std::optional<LaneOffset> lane_offset_from_points(
  const std::vector<std::pair<double, double>> & points, std::int64_t stamp_ns);

/// Where an overlay landmark lies on the route: every route position where its edge is driven
/// (a route may use an edge twice), from the path's one landmark-to-`s` mapping. Built once from
/// the snapshot and the route path.
class LandmarkIndex
{
public:
  struct Entry
  {
    uamc_course::LandmarkKind kind = uamc_course::LandmarkKind::StopLine;
    std::vector<double> s_m;  ///< route arc length of each pass; empty if not on the route
    double yaw_rad = 0.0;  ///< the landmark's own heading in the course (a line need not be square to the route)
  };

  LandmarkIndex(const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path);

  /// Null if the ID is not an overlay stop line, crosswalk, sign or bay.
  const Entry * find(const std::string & id) const;
  std::size_t size() const {return entries_.size();}
  const std::map<std::string, Entry> & entries() const {return entries_;}

private:
  std::map<std::string, Entry> entries_;
};

/// The longest stretch of the route with no landmark pass in it, the route's start and end
/// counting as its bounds (S-23).
struct LandmarkGap
{
  double from_s_m = 0.0;
  double to_s_m = 0.0;
  double length_m() const {return to_s_m - from_s_m;}
};
LandmarkGap longest_landmark_gap(const LandmarkIndex & index, double route_length_m);

/// One landmark report, whatever its source (lane image, detector, truth observer). Times are
/// nanoseconds on the odometry clock.
struct LandmarkObservation
{
  std::int64_t stamp_ns = 0;  ///< acquisition time of the observation
  std::string landmark_id;  ///< overlay ID; empty if the source could not associate it
  bool valid = true;  ///< the source's own validity flag
  bool crossed = false;  ///< the rear axle is at the landmark (ahead is then 0)
  bool ahead_valid = false;
  double ahead_m = 0.0;  ///< body frame: forward from the rear axle
  double lateral_m = 0.0;  ///< body frame: left positive
  double yaw_rad = 0.0;  ///< landmark heading minus vehicle heading
  double ahead_variance_m2 = 0.0;  ///< 0 or less: the configured default
};

/// An odometry sample: the rear-axle pose in the odometry frame.
struct OdomSample
{
  std::int64_t stamp_ns = 0;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

enum class Status { Uninitialised = 0, Acquiring = 1, Localised = 2, DeadReckoning = 3, Lost = 4 };

enum class SnapOutcome
{
  Accepted,
  Rejected,  ///< failed the jump gate
  Ignored  ///< not used: unknown landmark, not on the route, invalid, not started, frozen
};

/// The record of one snap decision (also kept for rejections).
struct SnapRecord
{
  std::int64_t stamp_ns = 0;  ///< the observation's stamp
  std::string landmark_id;
  SnapOutcome outcome = SnapOutcome::Ignored;
  double innovation_m = 0.0;  ///< measured minus estimated route position at the stamp
  double gate_m = 0.0;
  double applied_m = 0.0;  ///< the shift applied to the estimate (0 unless accepted)
  std::string detail;
};

/// Route-relative state published to consumers, mirrors `uamc_interfaces/RouteProgress`.
struct Progress
{
  std::int64_t stamp_ns = 0;  ///< the odometry the pose was computed for
  Status status = Status::Uninitialised;
  uamc_course::EdgeId edge = 0;  ///< 0 with no estimate
  double edge_s_m = 0.0;  ///< distance along the edge
  double route_s_m = 0.0;  ///< distance along the whole route
  double s_variance_m2 = 0.0;
  bool d_valid = false;
  double d_m = 0.0;
  bool psi_valid = false;
  double psi_rad = 0.0;
  std::int64_t correction_stamp_ns = 0;  ///< 0: no correction applied yet
  double correction_age_s = 0.0;
  double correction_size_m = 0.0;
  std::string correction_landmark_id;
  bool frozen = false;
  int snaps_accepted = 0;
  int snaps_rejected = 0;
  std::string reason;
};

/// A rigid transform `map` <- `odom`, planar.
struct MapFromOdom
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

/// Route-relative localizer (D3): the state is the position `s` along the route's one arc-length
/// parameterisation (T2's `ArcLengthPath`), with the sideways offset `d` and heading error `psi`
/// where they are measured. ROS-free.
///
///  - Prediction: `s` advances by the distance odometry says the rear axle travelled. While `d`
///    and `psi` are valid (briefly after the declared start or a landmark that measures them) the
///    advance follows the path projection; otherwise the car is assumed to be in its lane.
///  - Snaps: a landmark with a known overlay position corrects `s` by a Kalman gain from the
///    uncertainty (growing with distance) and the report's variance, measured at the report's
///    stamp so latency does not matter. A jump gate rejects an innovation beyond a bound that
///    scales with the same uncertainty; rejections are recorded.
///  - Start: initialised from a declared start pose (D12). A wrong start shows as a rejected
///    first snap and status LOST, never a silent jump.
class RouteLocalizer
{
public:
  RouteLocalizer(
    std::shared_ptr<const uamc_course::CourseSnapshot> course,
    std::shared_ptr<const uamc_course::ArcLengthPath> path, LocalizerConfig config = {});

  /// Initialise from the declared start pose. Returns the refusal reason, or empty on success; a
  /// refused start leaves the status UNINITIALISED. Resets the whole estimate.
  std::string start(const uamc_course::StartPose & start);

  /// Odometry (pose in the odom frame). The first sample after start only sets the reference.
  void update_odometry(const OdomSample & sample);

  /// Apply or reject a landmark report. Needs at least one odometry sample after `start`.
  SnapRecord snap(const LandmarkObservation & observation);

  /// Corrections are ignored while frozen (a maneuver such as parking runs bay-relative, T11).
  void set_frozen(bool frozen) {frozen_ = frozen;}

  /// The route runs where a lane offset may be used (B8a `lane_spans`). Empty: never.
  void set_lane_spans(std::vector<uamc_course::LaneSpan> spans) {lane_spans_ = std::move(spans);}
  /// Use a lane offset for `d` and `psi` (never `s`): inside a lane span, while Acquiring or
  /// Localised and not frozen, within the bounds and age, at most once per `lane_every_m`. Sets
  /// them valid for `lateral_valid_travel_m` and re-anchors `map <- odom` (blended). True when used.
  bool observe_lane(const LaneOffset & lane);

  /// Current state at the latest odometry sample.
  Progress progress() const;
  /// `map` <- `odom`: the slow correction frame (REP-105), the one to publish. Its target is set
  /// at the first odometry sample after `start` and again at each accepted snap, to the estimated
  /// map pose of the rear axle (the route point at `s`, shifted by `d` and turned by `psi` while
  /// those are valid; after a sign or bay snap with neither valid, by the car's current offset and
  /// heading, since a sign or bay measures `s` only) composed with the inverse of the odometry pose, and held between snaps. So
  /// the car's heading wobble in its lane is not absorbed into it, and a rejected snap leaves it
  /// alone. At an accepted snap the published value does not step: it blends from where it is to
  /// the new target over `correction_blend_m` of odometry travel (D3; a stopped car keeps the
  /// blend paused), x and y linearly and the yaw along the short way round. A snap during a blend
  /// restarts it from the current value, so corrections never stack. The route estimate
  /// (`progress()`) is not smoothed. Empty before the first sample.
  std::optional<MapFromOdom> map_from_odom() const {return map_from_odom_;}
  /// Where `map_from_odom()` is heading: the frame the current estimate implies.
  std::optional<MapFromOdom> target_map_from_odom() const {return target_;}

  const std::vector<SnapRecord> & records() const {return records_;}
  const uamc_course::ArcLengthPath & path() const {return *path_;}
  const LandmarkIndex & landmarks() const {return index_;}
  const LocalizerConfig & config() const {return config_;}

private:
  struct HistoryEntry
  {
    std::int64_t stamp_ns = 0;
    double s = 0.0;
    double d = 0.0;
    double psi = 0.0;
    double travel = 0.0;  ///< total distance travelled since start
  };

  struct Correction
  {
    std::int64_t stamp_ns = 0;  ///< odometry time at which it was applied
    double size_m = 0.0;
    std::string landmark_id;
  };

  HistoryEntry history_at(std::int64_t stamp_ns) const;
  /// Set the target frame from the estimate. While `d_` and `psi_` are not valid, the car is put
  /// `d` beside the route and turned `psi` from it (0: in its lane).
  void anchor_map_from_odom(double d = 0.0, double psi = 0.0);
  void advance_blend(double distance_m);
  double sigma_at_travel(double travel) const;
  Status status() const;

  std::shared_ptr<const uamc_course::CourseSnapshot> course_;
  std::shared_ptr<const uamc_course::ArcLengthPath> path_;
  LocalizerConfig config_;
  LandmarkIndex index_;

  bool started_ = false;
  bool frozen_ = false;
  bool lost_ = false;
  std::optional<OdomSample> last_;
  std::optional<MapFromOdom> map_from_odom_;  ///< published: blends towards `target_`
  std::optional<MapFromOdom> target_;
  MapFromOdom blend_from_;  ///< the published value when the current blend began
  double blend_travel_m_ = 0.0;  ///< odometry distance since then
  double s_ = 0.0;
  double d_ = 0.0;
  double psi_ = 0.0;
  bool lateral_valid_ = false;
  double lateral_travel_ = 0.0;
  double travel_ = 0.0;
  double sigma_corrected_ = 0.0;  ///< 1-sigma just after the last correction (or the start)
  double travel_at_correction_ = 0.0;
  std::optional<Correction> correction_;
  int accepted_ = 0;
  int rejected_ = 0;
  int consecutive_rejections_ = 0;
  std::string last_reason_;
  std::vector<uamc_course::LaneSpan> lane_spans_;
  std::optional<double> lane_travel_at_;  ///< travel at the last used lane offset
  std::deque<HistoryEntry> history_;
  std::vector<SnapRecord> records_;
};

const char * to_string(Status status);
const char * to_string(SnapOutcome outcome);

}  // namespace uamc_localization
