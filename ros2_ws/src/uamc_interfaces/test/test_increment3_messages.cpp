// Constructs each Increment 3 interface message and pins its constants and key fields.
// Consumers (T3b, T4, T5, T6, T8) build against these values, so a change here is a
// deliberate interface change, not a refactor.
#include <gtest/gtest.h>

#include <string>

#include "uamc_interfaces/msg/bay_observation.hpp"
#include "uamc_interfaces/msg/bay_state.hpp"
#include "uamc_interfaces/msg/decision_record.hpp"
#include "uamc_interfaces/msg/handler_proposal.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"
#include "uamc_interfaces/msg/named_source_ref.hpp"
#include "uamc_interfaces/msg/object_instance.hpp"
#include "uamc_interfaces/msg/object_observation.hpp"
#include "uamc_interfaces/msg/observation_meta.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_interfaces/msg/sign_instance.hpp"
#include "uamc_interfaces/msg/sign_observation.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/signal_state.hpp"
#include "uamc_interfaces/msg/task_state.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_interfaces/msg/zone_state.hpp"
#include "uamc_interfaces/msg/basic_state_v2.hpp"

namespace m = uamc_interfaces::msg;

TEST(Increment3Messages, TaskStateCarriesBasicAndQualification) {
  EXPECT_EQ(m::TaskState::STATE_TRAVEL, 0);
  EXPECT_EQ(m::TaskState::STATE_HOLD, 1);
  EXPECT_EQ(m::TaskState::STATE_FINISH, 2);
  EXPECT_EQ(m::TaskState::STATE_FAULT, 3);
  EXPECT_EQ(m::TaskState::FINISH_NOT_REACHED, 0);
  EXPECT_EQ(m::TaskState::FINISH_IN_BAND, 1);
  EXPECT_EQ(m::TaskState::FINISH_PROVEN, 2);
  EXPECT_EQ(m::TaskState::COVERAGE_UNKNOWN, m::BasicStateV2::UNKNOWN);
  EXPECT_EQ(m::TaskState::COVERAGE_CLEAR, m::BasicStateV2::CLEAR);
  EXPECT_EQ(m::TaskState::COVERAGE_OCCUPIED, m::BasicStateV2::OCCUPIED);

  m::TaskState state;
  EXPECT_EQ(state.epoch, 0u);
  EXPECT_FALSE(state.route_valid);
  EXPECT_FALSE(state.reverse_allowed);
  EXPECT_EQ(state.finish_status, m::TaskState::FINISH_NOT_REACHED);
  state.identity.run_id = "run";
  state.task_id = "basic_heat";
  state.handler = "basic_heat";
  state.phase = "STOP_AT_FINISH";
  state.phase_id = m::BasicStateV2::STOP_AT_FINISH;
  state.state = m::TaskState::STATE_HOLD;
  state.hold = true;
  state.epoch = 7;
  state.route_edge_id = "edge_12";
  state.route_s_m = 1.5;
  state.sources.resize(2);
  state.sources[0].name = "camera";
  state.sources[1].name = "scan";
  EXPECT_EQ(state.sources.size(), 2u);
  EXPECT_EQ(state.phase_id, 9);
}

TEST(Increment3Messages, ObservationMetaSources) {
  EXPECT_EQ(m::ObservationMeta::SOURCE_UNKNOWN, 0);
  EXPECT_EQ(m::ObservationMeta::SOURCE_CAMERA, 1);
  EXPECT_EQ(m::ObservationMeta::SOURCE_LIDAR, 2);
  EXPECT_EQ(m::ObservationMeta::SOURCE_WIFI, 3);
  EXPECT_EQ(m::ObservationMeta::SOURCE_TRUTH, 4);
  EXPECT_EQ(m::ObservationMeta::SOURCE_FUSED, 5);
  m::ObservationMeta meta;
  EXPECT_EQ(meta.source, m::ObservationMeta::SOURCE_UNKNOWN);
  EXPECT_FALSE(meta.valid);
}

TEST(Increment3Messages, SignalStateDefaultsToUnknown) {
  EXPECT_EQ(m::SignalState::UNKNOWN, 0);
  EXPECT_EQ(m::SignalState::RED, 1);
  EXPECT_EQ(m::SignalState::YELLOW, 2);
  EXPECT_EQ(m::SignalState::GREEN, 3);
  m::SignalObservation observation;
  observation.signals.resize(1);
  EXPECT_EQ(observation.signals[0].state, m::SignalState::UNKNOWN);
  observation.signals[0].movement_id = "mv_a_to_b";
  observation.meta.source = m::ObservationMeta::SOURCE_TRUTH;
}

TEST(Increment3Messages, OccupancyUsesExistingCoverageValues) {
  EXPECT_EQ(m::BayState::UNKNOWN, m::BasicStateV2::UNKNOWN);
  EXPECT_EQ(m::BayState::FREE, m::BasicStateV2::CLEAR);
  EXPECT_EQ(m::BayState::OCCUPIED, m::BasicStateV2::OCCUPIED);
  EXPECT_EQ(m::ZoneState::UNKNOWN, m::BasicStateV2::UNKNOWN);
  EXPECT_EQ(m::ZoneState::CLEAR, m::BasicStateV2::CLEAR);
  EXPECT_EQ(m::ZoneState::OCCUPIED, m::BasicStateV2::OCCUPIED);
  m::BayObservation bays;
  bays.bays.resize(1);
  bays.bays[0].bay_id = "bay_3";
  EXPECT_EQ(bays.bays[0].occupancy, m::BayState::UNKNOWN);
  m::ZoneObservation zones;
  zones.zones.resize(1);
  zones.zones[0].zone_id = "ring_yield_1";
  EXPECT_EQ(zones.zones[0].occupancy, m::ZoneState::UNKNOWN);
}

TEST(Increment3Messages, SignAndObjectObservations) {
  m::SignObservation signs;
  signs.signs.resize(1);
  signs.signs[0].sign_class = "stop";
  signs.signs[0].landmark_id = "";
  EXPECT_FALSE(signs.signs[0].range_valid);
  EXPECT_EQ(m::ObjectInstance::CLASS_UNKNOWN, 0);
  EXPECT_EQ(m::ObjectInstance::CLASS_CAR, 1);
  EXPECT_EQ(m::ObjectInstance::CLASS_PEDESTRIAN, 2);
  EXPECT_EQ(m::ObjectInstance::CLASS_OBSTACLE, 3);
  m::ObjectObservation objects;
  objects.objects.resize(1);
  EXPECT_FALSE(objects.objects[0].velocity_valid);
}

TEST(Increment3Messages, RouteProgressStatus) {
  EXPECT_EQ(m::RouteProgress::UNINITIALISED, 0);
  EXPECT_EQ(m::RouteProgress::ACQUIRING, 1);
  EXPECT_EQ(m::RouteProgress::LOCALISED, 2);
  EXPECT_EQ(m::RouteProgress::DEAD_RECKONING, 3);
  EXPECT_EQ(m::RouteProgress::LOST, 4);
  m::RouteProgress progress;
  EXPECT_EQ(progress.status, m::RouteProgress::UNINITIALISED);
  progress.edge_id = "edge_12";
  progress.s_m = 0.4;
  EXPECT_FALSE(progress.d_valid);
  EXPECT_EQ(progress.route_s_m, 0.0);
  EXPECT_EQ(progress.snaps_accepted, 0U);
  EXPECT_EQ(progress.snaps_rejected, 0U);
}

TEST(Increment3Messages, LandmarkEventKinds) {
  EXPECT_EQ(m::LandmarkEvent::KIND_UNKNOWN, 0);
  EXPECT_EQ(m::LandmarkEvent::KIND_STOP_LINE, 1);
  EXPECT_EQ(m::LandmarkEvent::KIND_CROSSWALK, 2);
  EXPECT_EQ(m::LandmarkEvent::KIND_SIGN, 3);
  EXPECT_EQ(m::LandmarkEvent::KIND_FINISH, 4);
  EXPECT_EQ(m::LandmarkEvent::KIND_BAY, 5);
  EXPECT_EQ(m::LandmarkEvent::EVENT_OBSERVED, 0);
  EXPECT_EQ(m::LandmarkEvent::EVENT_CROSSED, 1);
  m::LandmarkEvent event;
  event.landmark_id = "stopline_a";
  EXPECT_FALSE(event.ahead_valid);
  EXPECT_FALSE(event.along_route_valid);
}

TEST(Increment3Messages, DecisionRecordHoldsProposals) {
  EXPECT_EQ(m::HandlerProposal::KIND_CONSTRAINT, 0);
  EXPECT_EQ(m::HandlerProposal::KIND_MANEUVER, 1);
  m::DecisionRecord record;
  record.proposals.resize(2);
  record.proposals[0].handler_id = "signal_j1";
  record.proposals[0].hold = true;
  record.hold_owner = "signal_j1";
  record.path_owner = "lane";
  EXPECT_FALSE(record.speed_capped);
  EXPECT_EQ(record.proposals.size(), 2u);
}
