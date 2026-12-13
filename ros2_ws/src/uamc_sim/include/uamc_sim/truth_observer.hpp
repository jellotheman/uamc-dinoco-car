#pragma once

// ROS-free core of the sim truth observer (Increment 3, D11).
//
// Given the car's TRUE pose and the course the simulator drew, it computes what the
// real detectors will later report: signs and signal heads inside the camera's field
// of view and range, bay and zone occupancy, and landmark crossings, with stated noise
// and dropouts. The node (truth_observer_node.cpp) turns the results into the typed
// observation messages; nothing here knows about ROS.

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <stdexcept>
#include <utility>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"

namespace YAML
{
class Node;
}

namespace uamc_sim
{

// Simulation fault hook scoped to signal observations. Stale mode first publishes
// visible observations, then suppresses this publisher while other topics continue.
class SignalPublishGate
{
public:
  explicit SignalPublishGate(const std::string & mode) : mode_(mode)
  {
    if (mode != "normal" && mode != "unknown" && mode != "stale") {
      throw std::invalid_argument("Unknown signal observation mode");
    }
  }
  bool force_unknown() const {return mode_ == "unknown";}
  bool publish(bool visible)
  {
    if (mode_ != "stale") {return true;}
    if (visible_count_ >= 3) {return false;}
    if (visible) {++visible_count_;}
    return true;
  }
private:
  std::string mode_;
  unsigned visible_count_{0};
};

struct Pose2
{
  double x = 0.0;  ///< course frame (equals the world frame), metres
  double y = 0.0;
  double yaw = 0.0;  ///< radians; the pose is the rear axle (base_link)
};

struct Vec3
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

/// The forward camera as the simulator model has it (profile.yaml): a pinhole with a
/// horizontal field of view, tilted down by `pitch_rad`, mounted `x_m` ahead of the rear axle.
struct CameraModel
{
  double x_m = 0.23;
  double y_m = 0.0;
  double height_m = 0.215;  ///< above the floor (rear axle height + mount height)
  double pitch_rad = 0.30;  ///< positive looks down
  double hfov_rad = 1.5;
  double vfov_rad = 1.217;  ///< from the image aspect ratio
  double near_m = 0.05;
};

/// Read the camera from the simulator's vehicle profile (camera_* and rear_axle_height).
CameraModel camera_from_profile(const YAML::Node & profile);

Vec3 camera_position(const CameraModel & camera, const Pose2 & car);

/// Where a world point is in the camera's view.
struct View
{
  bool in_fov = false;  ///< in front of the lens and inside the horizontal and vertical field of view
  double range_m = 0.0;  ///< horizontal distance from the lens
};
View view_of(const CameraModel & camera, const Pose2 & car, const Vec3 & point);

/// A surface that faces along -x of `face_yaw` (signs and signal heads face the oncoming
/// car) is seen when the lens is within `max_angle_rad` of its normal.
bool faces_camera(
  const CameraModel & camera, const Pose2 & car, double x, double y, double face_yaw,
  double max_angle_rad);

/// A point in the car's frame: ahead of the rear axle, left of it, and as polar range and bearing.
struct BodyRelative
{
  double ahead_m = 0.0;
  double left_m = 0.0;
  double range_m = 0.0;
  double bearing_rad = 0.0;
};
BodyRelative body_relative(const Pose2 & car, double x, double y);

/// Seeded random source: Gaussian errors and Bernoulli dropouts. The same seed and the same
/// sequence of calls give the same results on one platform.
class NoiseModel
{
public:
  explicit NoiseModel(std::uint64_t seed) : engine_(seed) {}
  double gaussian(double sigma);  ///< zero-mean error; exactly 0 for sigma <= 0
  bool dropped(double probability);  ///< true with the given probability (never for p <= 0)

private:
  std::mt19937_64 engine_;
};

struct ObserverConfig
{
  double sign_range_m = 1.5;  ///< S2: signs are usable to about 1.5 m
  double signal_range_m = 2.3;  ///< S2 read a lit lamp at 2 m; 2.3 m is a sim assumption (car check C3)
  double landmark_range_m = 1.5;  ///< white paint on the floor
  double area_range_m = 1.5;  ///< bays and zones
  double max_view_angle_rad = 1.309;  ///< 75 degrees off a sign's normal
  double range_sigma_m = 0.02;  ///< Gaussian error of a sign's range
  double bearing_sigma_rad = 0.01;  ///< Gaussian error of a sign's bearing
  double along_sigma_m = 0.02;  ///< Gaussian error along the track (landmark ahead and s)
  double dropout_probability = 0.02;  ///< per sign, signal head, bay and zone each tick
  double event_dropout_probability = 0.0;  ///< per landmark event
  std::uint64_t seed = 1;
  double footprint_half_width_m = 0.125;
  double rearm_distance_m = 0.15;  ///< a crossed landmark re-arms once this far behind
  double abeam_limit_m = 0.6;  ///< sideways reach for a sign or bay to count as passed
  std::set<std::string> occupied_bays;  ///< occupancy hook: placed objects, none yet
  std::set<std::string> occupied_zones;
  /// Scheduled occupancy: the zone is occupied while the observer's time is before this (sim s).
  std::map<std::string, double> occupied_zones_until_s;
  /// Late occupancy: occupied from `first` (sim s) until `second`; a negative `second` never clears.
  std::map<std::string, std::pair<double, double>> occupied_zones_from_s;
};

struct SignSeen
{
  std::string sign_id;
  std::string sign_class;
  double range_m = 0.0;  ///< from the rear axle, with the stated noise
  double bearing_rad = 0.0;
};

struct BaySeen
{
  std::string bay_id;
  bool occupied = false;
  double coverage = 0.0;
  Pose2 relative;  ///< the bay centre in the car's frame (x ahead, y left, yaw relative)
};

struct ZoneSeen
{
  std::string zone_id;
  bool occupied = false;
  double coverage = 0.0;
};

struct LandmarkSeen
{
  std::string landmark_id;
  std::uint8_t kind = 0;  ///< LandmarkEvent::KIND_*
  bool crossed = false;  ///< EVENT_CROSSED, else EVENT_OBSERVED
  double ahead_m = 0.0;
  double lateral_m = 0.0;
  double yaw_rad = 0.0;
  bool along_route_valid = false;
  std::string edge_id;
  double s_m = 0.0;
};

struct Observations
{
  std::vector<SignSeen> signs;
  std::vector<std::string> signal_heads;  ///< overlay signal IDs whose head is in view and range
  std::vector<BaySeen> bays;
  std::vector<ZoneSeen> zones;
  std::vector<LandmarkSeen> landmarks;
};

struct SignalHead
{
  std::string id;
  Pose2 pose;
  std::vector<std::string> movements;
};

struct SignPlacement
{
  std::string id;
  std::string sign_class;
  Pose2 pose;
};

struct Landmark
{
  std::string id;
  std::uint8_t kind = 0;
  Pose2 pose;  ///< reference point; yaw is the direction of travel it applies to
  bool directional = true;
  Vec3 sight;  ///< the point the camera has to see for an OBSERVED event
  double lateral_limit_m = 0.3;  ///< sideways reach from the rear axle for a crossing
  double range_m = 1.5;
  bool needs_face = false;  ///< signs: must face the camera too
  std::string edge_id;  ///< the landmark's edge, reported while it is on the route
  /// Route position of every pass of the landmark's edge (a loop drives it more than once);
  /// empty when the landmark is not on the route. An event carries the pass nearest the car.
  std::vector<double> route_s;
};

struct BayPlacement
{
  std::string id;
  Pose2 centre;
  std::vector<Vec3> samples;  ///< corners and centre on the floor
};

struct ZoneArea
{
  std::string id;
  std::vector<Vec3> samples;  ///< polygon vertices and centroid on the floor
};

/// Everything drawn in the simulator that the observer reports on, in the world frame.
struct TruthScene
{
  CameraModel camera;
  std::vector<SignPlacement> signs;
  std::vector<SignalHead> heads;
  std::vector<Landmark> landmarks;
  std::vector<BayPlacement> bays;
  std::vector<ZoneArea> zones;
  std::shared_ptr<const uamc_course::ArcLengthPath> route;  ///< empty when no route is given
};

/// Build the scene from the course snapshot (IDs, edges, offsets, zones), the world index the
/// simulator launch wrote (which items were drawn, and where signs and signal heads stand) and
/// the camera. Stop line, crosswalk and bay poses are the snapshot's landmark poses. When `route`
/// is set each landmark on one of its edges gets its along-route positions (every pass) from the
/// path.
TruthScene build_scene(
  const uamc_course::CourseSnapshot & course, const YAML::Node & world_index,
  const CameraModel & camera, std::shared_ptr<const uamc_course::ArcLengthPath> route,
  const ObserverConfig & config);

/// The observer: stateful only for landmark crossings (previous pose, armed flags) and the RNG.
class TruthObserver
{
public:
  TruthObserver(TruthScene scene, ObserverConfig config);

  /// What the car sees at `car`. Call once per tick with the true pose.
  Observations observe(const Pose2 & car, double time_s = 0.0);

  /// Allow a fresh observed event for each currently visible landmark, without rearming crossings.
  void begin_visibility_epoch();

  const TruthScene & scene() const {return scene_;}
  const ObserverConfig & config() const {return config_;}

  /// The car's true place on the route as of the last `observe` (none without a route or before
  /// the first call): the projection of the pose onto the route path, tracked in a window around
  /// the previous position so a route that passes a spot twice stays on the right pass.
  const std::optional<uamc_course::Projection> & route_position() const {return position_;}

private:
  struct LandmarkState
  {
    bool visible = false;
    bool armed = true;
  };

  TruthScene scene_;
  ObserverConfig config_;
  NoiseModel noise_;
  std::optional<Pose2> previous_;
  std::optional<uamc_course::Projection> position_;
  std::vector<LandmarkState> state_;
};

}  // namespace uamc_sim
