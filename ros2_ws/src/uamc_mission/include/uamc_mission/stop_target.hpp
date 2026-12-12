#ifndef UAMC_MISSION__STOP_TARGET_HPP_
#define UAMC_MISSION__STOP_TARGET_HPP_

#include <optional>
#include <string>
#include <string_view>

#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/rule_handler.hpp"

namespace uamc
{
// The one place that decides WHERE the car stops for a stop line (finding 2 of the redundancy
// audit; the overlay decides the RULE, `uamc_course`). Every handler that stops at a line reads
// its distance from `decide_stop_target`:
//
//   - the camera's stop line, when there is no course expectation (Basic) or when it is seen
//     within `camera_agreement_m` of where the route says the line is;
//   - otherwise the route position (the overlay line's place on the route minus the car's
//     `route_s_m`) minus `route_margin_m`, so the car stops short of a place known only to
//     route accuracy; used only while the matcher is LOCALISED;
//   - otherwise nothing.
//
// A sign the camera confirms is never a position: `check_sign` only compares its type with the
// overlay's rule. The matcher keeps using camera lines as snaps (its own jump gate).
// The camera distance and the route distance share one reference: the landmark conversion in
// perception adds the camera distance to the car's route position as it is.

// The overlay's stop line as the route sees it: its rule, and where it is along the route.
struct ExpectedStop
{
  uamc_course::StopRule rule{uamc_course::StopRule::Stop};
  double route_s_m{0.0};
};

// Where `line_id` lies on `path` at or after `from_s_m` (a little behind is tolerated). Empty for
// an unknown ID, a line that is not on the route, or one already behind.
std::optional<ExpectedStop> expected_stop_ahead(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::string & line_id, double from_s_m);

enum class StopTargetSource {None, Camera, Route};

struct StopTarget
{
  // Metres ahead to the line; empty when there is no usable line.
  std::optional<double> distance_m;
  StopTargetSource source{StopTargetSource::None};
};

struct StopTargetLimits
{
  // A camera line this close to the route's expectation is the line (provisional: sim value).
  double camera_agreement_m{0.30};
  // Subtracted from a route-only distance (provisional: a few route-position sigmas of the matcher).
  double route_margin_m{0.15};
};

StopTarget decide_stop_target(
  std::optional<double> camera_distance_m, const std::optional<ExpectedStop> & expected,
  const HandlerInput & input, const StopTargetLimits & limits);

// Whether a sign the camera confirmed says the same as the overlay's rule for the approach.
enum class SignCheck {Agrees, Mismatch, NotARuleSign};

SignCheck check_sign(std::string_view sign_type, uamc_course::StopRule rule);
}  // namespace uamc

#endif  // UAMC_MISSION__STOP_TARGET_HPP_
