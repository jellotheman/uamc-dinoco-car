#ifndef UAMC_MISSION__STOP_TARGET_HPP_
#define UAMC_MISSION__STOP_TARGET_HPP_

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/route_evidence.hpp"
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
// Either distance is to the stop point: the line, or the near edge of the crosswalk before it that
// the car holds short of (`ExpectedStop::hold_short_m`).
//
// A sign the camera confirms is never a position: `check_sign` only compares its type with the
// overlay's rule. The matcher keeps using camera lines as snaps (its own jump gate).
// The camera distance and the route distance share one reference: the landmark conversion in
// perception adds the camera distance to the car's route position as it is.

// The overlay's stop line as the route sees it: its rule, where it is along the route, and how
// far before it the car holds instead (`hold_short_of_crosswalks`; 0: at the line).
struct ExpectedStop
{
  uamc_course::StopRule rule{uamc_course::StopRule::Stop};
  double route_s_m{0.0};
  double hold_short_m{0.0};
  // The stop point: where the front must stay behind while the car holds.
  double hold_s_m() const {return route_s_m - hold_short_m;}
};

// Where a crosswalk lies on the route: from its near edge to its far edge, metres.
struct RouteSpan
{
  double near_s_m{0.0};
  double far_s_m{0.0};
};

// Every pass of the route over an overlay crosswalk, in route order (whether or not the task
// yields to it: no hold may stand on any crosswalk).
std::vector<RouteSpan> crosswalk_spans(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path);

// Never stop on a crosswalk (T12 rules; REQ-BASIC-02, REQ-ROUTE-02): when a hold for `stop` could
// leave any part of the car on a crosswalk, the car holds short of that crosswalk's near edge
// instead, with the same margins, and again for any crosswalk before that one. `reach_m` is how far
// behind its stop point a holding car's footprint can extend: the route margin, the stop distance
// (the front overhang plus the stop target) and the rear overhang. A crosswalk beyond the stop
// point, or one starting at it (a crosswalk's own line), changes nothing. The line itself stays
// where it is (`route_s_m`); a handler commits to entry once the front passes the stop point
// (`hold_s_m`), so permission lost on the crosswalk does not stop the car there (Q-2).
ExpectedStop hold_short_of_crosswalks(
  ExpectedStop stop, const std::vector<RouteSpan> & crosswalks, double reach_m);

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
  // Route handlers use the camera's stop-line distance (S-22). Off until the stop-bar answer (D10)
  // and a perception producer for the course bars; Basic's handlers do not read it.
  bool route_camera_lines{false};
};

StopTarget decide_stop_target(
  std::optional<double> camera_distance_m, const std::optional<ExpectedStop> & expected,
  const HandlerInput & input, const StopTargetLimits & limits);

// The camera stop-line distance a route handler may use: the evidence's, when the switch is on
// and it is no older than `timeout_ns`; otherwise none.
std::optional<double> route_camera_line(
  const RouteEvidence & evidence, const HandlerInput & input, const StopTargetLimits & limits,
  std::int64_t timeout_ns);

// Whether a sign the camera confirmed says the same as the overlay's rule for the approach.
enum class SignCheck {Agrees, Mismatch, NotARuleSign};

SignCheck check_sign(std::string_view sign_type, uamc_course::StopRule rule);
}  // namespace uamc

#endif  // UAMC_MISSION__STOP_TARGET_HPP_
