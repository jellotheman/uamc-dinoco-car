#ifndef UAMC_MISSION__PARKING_HANDLER_HPP_
#define UAMC_MISSION__PARKING_HANDLER_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/parking_plan.hpp"
#include "uamc_mission/rule_handler.hpp"
#include "uamc_mission/signal_handler.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
// The assigned bay on the route and the two places the handler acts at (D7, T11).
struct ParkingRoute
{
  std::string bay_id;
  // The bay in the course frame (the handler works in the frame of the evidence's `bay_centre`;
  // only the size is used from here).
  BayFrame bay{};
  // Rear-axle route position by which the bay must have been seen free, or the car holds.
  double inspect_s_m{0.0};
  // Rear-axle route position where the car stops to begin the reverse maneuver.
  double start_s_m{0.0};
};

struct ParkingTuning
{
  double radius_m{0.60};
  double tail_m{0.10};
  // How far past the arcs' ideal start the car is asked to stop: the lead-in makes up the
  // difference, while a car that stops short cannot be planned. The car stops about 0.05 m before
  // its stop target (the hold starts early), so the margin leaves 0.07 m of lead-in.
  double start_margin_m{0.12};
  // Distance from the front bumper to the bay's near edge at which the car must have seen the bay.
  double look_m{0.60};
};

// The assigned bay's place on `path` (its centre projected on the route, which must run along it)
// and the stopping places derived from it. Empty for an unknown bay, an entry the overlay marks
// forward-only (reverse is the default; forward entry is not built), a route that does not run
// along the bay, or a lateral shift two arcs cannot make.
std::optional<ParkingRoute> parking_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::string & bay_id, const ParkingFootprint & footprint, const ParkingTuning & tuning);

struct ParkingConfig
{
  ParkingFootprint footprint{0.30, 0.10, 0.125};
  ParkingTuning tuning;
  double cruise_mps{0.16};
  double reverse_mps{0.06};
  std::int64_t evidence_timeout_ns{350'000'000};
  std::int64_t standstill_dwell_ns{450'000'000};
  double standstill_speed_mps{0.015};
  double spacing_m{0.02};
  // Brake distance: the handler asks for the stop this far before the place it wants to stop at.
  double stop_ahead_m{0.08};
  double max_start_yaw_rad{0.20};
  double max_cross_track_m{0.10};
  // The criteria for the bay pose: the parking task definition's (provisional until the organiser
  // gives tolerances), so the handler and the offline scorer cannot disagree.
  double finish_clearance_m{uamc::task::FinishRule{}.bay_min_clearance_m};
  double finish_heading_rad{uamc::task::FinishRule{}.bay_max_heading_rad};
  // D7's corrections: when the car stands outside the criteria at a measured standstill it makes
  // up to `max_corrections` short moves in the bay's frame (see `plan_correction`).
  int max_corrections{2};
  // The car's own pose is not exact (in the sim run it was 1.4 cm sideways and 1 degree off the
  // truth after the maneuver), so it tries to park this much better than the criteria before it
  // finishes; a pose that stays inside the criteria itself after the corrections still finishes.
  double aim_clearance_margin_m{0.015};
  double aim_heading_margin_rad{0.0175};
  double correction_radius_m{0.50};
  double correction_tail_m{0.04};
  // A correction keeps the footprint this far from the bay's end lines, well inside the criteria.
  double correction_edge_margin_m{0.04};
  // The plan's end is asked for this far before its end so the car stops on it.
  double end_margin_m{0.04};
};

enum class ParkingPhase {Approach = 0, Positioning = 1, Reversing = 2, Settling = 3, Correcting = 4};

// Park in the assigned bay: drive the route, check the bay is free, stop at the maneuver's start,
// reverse into the bay along a planned path, correct a pose outside the criteria with up to two
// short moves, and finish in the bay's pose. The occupancy decision comes
// first and a bay that is occupied, or not seen free, is never entered. The handler never
// commands the car: it asks for holds, the path and a (reverse) speed cap, like every handler.
class ParkingHandler : public RuleHandler<RouteEvidence>
{
public:
  ParkingHandler(ParkingRoute route, ParkingConfig config)
  : route_(std::move(route)), config_(config) {}
  const char * id() const override {return "parking";}
  HandlerKind kind() const override {return HandlerKind::Maneuver;}
  Proposal propose(const HandlerInput & input, const RouteEvidence & evidence) override;
  bool done() const override {return false;}

  ParkingPhase phase() const {return phase_;}
  // The corrections begun so far.
  int corrections() const {return corrections_;}
  // The reference the tracker follows while reversing or correcting (mirrored in x for a move
  // driven backward), for the car's pose now; empty otherwise.
  // `pad_m` extends it beyond the plan's end (see `mirror_reverse_reference`).
  std::optional<MirroredReference> reverse_reference(const AxlePose & car, double pad_m = 0.0) const;

private:
  Proposal approach(const HandlerInput & input, const RouteEvidence & evidence);
  Proposal position(const HandlerInput & input, const RouteEvidence & evidence);
  Proposal reverse(const HandlerInput & input, const RouteEvidence & evidence);
  Proposal settle(const HandlerInput & input, const RouteEvidence & evidence);

  ParkingRoute route_;
  ParkingConfig config_;
  ParkingPhase phase_{ParkingPhase::Approach};
  bool verified_{false};
  BayFrame bay_{};
  std::vector<AxlePose> plan_;
  std::size_t index_{0};
  bool backward_{true};
  int corrections_{0};
};
}  // namespace uamc

#endif  // UAMC_MISSION__PARKING_HANDLER_HPP_
