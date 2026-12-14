#include <gtest/gtest.h>

#include "uamc_mission/signal_observations.hpp"

TEST(SignalObservations, BindsBothIdsAndRequiresACompleteValidExitObservation)
{
  uamc_interfaces::msg::SignalObservation signal;
  signal.meta.valid = true;
  signal.header.stamp.sec = 5;
  uamc_interfaces::msg::SignalState light;
  light.signal_id = "head";
  light.movement_id = "straight";
  light.state = light.GREEN;
  light.confidence = 1.0;
  signal.signals.push_back(light);
  uamc_interfaces::msg::ZoneObservation zones;
  zones.meta.valid = true;
  zones.header.stamp.sec = 5;
  uamc_interfaces::msg::ZoneState exit;
  exit.zone_id = "exit";
  exit.occupancy = exit.CLEAR;
  exit.coverage = 1.0;
  exit.confidence = 1.0;
  zones.zones.push_back(exit);
  auto result = uamc::signal_observations(signal, zones, "head", "straight", "exit");
  EXPECT_EQ(result.signal, uamc::SignalAspect::Green);
  EXPECT_EQ(result.exit, uamc_assessment::Coverage::Clear);
  EXPECT_EQ(result.signal_stamp_ns, 5'000'000'000);
  EXPECT_EQ(result.exit_stamp_ns, 5'000'000'000);
  result = uamc::signal_observations(signal, zones, "other", "straight", "exit");
  EXPECT_EQ(result.signal, uamc::SignalAspect::Unknown);
  zones.zones[0].coverage = 0.5;
  result = uamc::signal_observations(signal, zones, "head", "straight", "exit");
  EXPECT_EQ(result.exit, uamc_assessment::Coverage::Unknown);
  zones.zones[0].coverage = 1.0;
  zones.zones.push_back(zones.zones[0]);
  result = uamc::signal_observations(signal, zones, "head", "straight", "exit");
  EXPECT_EQ(result.exit, uamc_assessment::Coverage::Unknown);
  zones.zones.pop_back();
  signal.signals.push_back(signal.signals[0]);
  result = uamc::signal_observations(signal, zones, "head", "straight", "exit");
  EXPECT_EQ(result.signal, uamc::SignalAspect::Unknown);
  signal.signals.pop_back();
  result = uamc::signal_observations(signal, zones, "head", "turn", "exit");
  EXPECT_EQ(result.signal, uamc::SignalAspect::Unknown);
  zones.meta.valid = false;
  zones.zones[0].coverage = 1.0;
  result = uamc::signal_observations(signal, zones, "head", "straight", "exit");
  EXPECT_EQ(result.exit, uamc_assessment::Coverage::Unknown);
}

TEST(SignalObservations, AYieldZoneIsClearOrOccupiedOnlyWhenFullyObserved)
{
  uamc_interfaces::msg::ZoneObservation zones;
  zones.meta.valid = true;
  zones.header.stamp.sec = 7;
  uamc_interfaces::msg::ZoneState ring;
  ring.zone_id = "ring";
  ring.occupancy = ring.OCCUPIED;
  ring.coverage = 1.0;
  ring.confidence = 1.0;
  zones.zones.push_back(ring);
  auto result = uamc::zone_observations(zones, {"ring", "other"});
  EXPECT_EQ(result.at("ring").coverage, uamc_assessment::Coverage::Occupied);
  EXPECT_EQ(result.at("ring").stamp_ns, 7'000'000'000);
  EXPECT_EQ(result.at("other").coverage, uamc_assessment::Coverage::Unknown);
  zones.zones[0].occupancy = ring.CLEAR;
  EXPECT_EQ(uamc::zone_observations(zones, {"ring"}).at("ring").coverage, uamc_assessment::Coverage::Clear);
  zones.zones[0].coverage = 0.8;
  EXPECT_EQ(uamc::zone_observations(zones, {"ring"}).at("ring").coverage, uamc_assessment::Coverage::Unknown);
}

TEST(SignalObservations, BayIsFreeOrOccupiedOnlyWhenFullyObservedAndUnambiguous)
{
  using uamc_assessment::Coverage;
  uamc_interfaces::msg::BayObservation bays;
  bays.meta.valid = true;
  bays.header.stamp.sec = 9;
  uamc_interfaces::msg::BayState bay;
  bay.bay_id = "bay_s2";
  bay.occupancy = bay.FREE;
  bay.coverage = 1.0;
  bay.confidence = 1.0;
  bays.bays.push_back(bay);
  auto result = uamc::bay_observations(bays, "bay_s2");
  EXPECT_EQ(result.bay, Coverage::Clear);
  EXPECT_EQ(result.bay_stamp_ns, 9'000'000'000);
  bays.bays[0].occupancy = bay.OCCUPIED;
  EXPECT_EQ(uamc::bay_observations(bays, "bay_s2").bay, Coverage::Occupied);
  // Unknown, partly seen, another bay, a doubled bay and an invalid observation are all unknown.
  bays.bays[0].occupancy = bay.UNKNOWN;
  EXPECT_EQ(uamc::bay_observations(bays, "bay_s2").bay, Coverage::Unknown);
  bays.bays[0].occupancy = bay.FREE;
  bays.bays[0].coverage = 0.9;
  EXPECT_EQ(uamc::bay_observations(bays, "bay_s2").bay, Coverage::Unknown);
  bays.bays[0].coverage = 1.0;
  EXPECT_EQ(uamc::bay_observations(bays, "bay_s1").bay, Coverage::Unknown);
  bays.bays[0].confidence = 0.0;
  EXPECT_EQ(uamc::bay_observations(bays, "bay_s2").bay, Coverage::Unknown);
  bays.bays[0].confidence = 1.0;
  bays.bays.push_back(bays.bays[0]);
  EXPECT_EQ(uamc::bay_observations(bays, "bay_s2").bay, Coverage::Unknown);
  bays.bays.pop_back();
  bays.meta.valid = false;
  EXPECT_EQ(uamc::bay_observations(bays, "bay_s2").bay, Coverage::Unknown);
}

TEST(SignalObservations, SomeoneSeenInAPartlyObservedZoneIsOccupiedButNothingSeenIsNotClear)
{
  uamc_interfaces::msg::ZoneObservation zones;
  zones.meta.valid = true;
  zones.header.stamp.sec = 7;
  uamc_interfaces::msg::ZoneState crossing;
  crossing.zone_id = "cw";
  crossing.occupancy = crossing.OCCUPIED;
  crossing.coverage = 0.3;
  crossing.confidence = 1.0;
  zones.zones.push_back(crossing);
  auto result = uamc::zone_observation(zones, "cw");
  EXPECT_EQ(result.coverage, uamc_assessment::Coverage::Occupied);
  EXPECT_EQ(result.stamp_ns, 7'000'000'000);
  // The junction exit holds on it too, and the ring (zone_observations) reports the same.
  EXPECT_EQ(uamc::zone_observations(zones, {"cw"}).at("cw").coverage, uamc_assessment::Coverage::Occupied);
  zones.zones[0].occupancy = crossing.CLEAR;
  EXPECT_EQ(uamc::zone_observation(zones, "cw").coverage, uamc_assessment::Coverage::Unknown);
  zones.zones[0].occupancy = crossing.OCCUPIED;
  zones.zones[0].coverage = 0.0;
  EXPECT_EQ(uamc::zone_observation(zones, "cw").coverage, uamc_assessment::Coverage::Unknown);
  zones.zones[0].coverage = 0.3;
  zones.zones[0].confidence = 0.0;
  EXPECT_EQ(uamc::zone_observation(zones, "cw").coverage, uamc_assessment::Coverage::Unknown);
}

namespace
{
using uamc_interfaces::msg::ZoneState;
using uamc_assessment::Coverage;
ZoneState row(const std::string & id, uint8_t occupancy, float confidence, float coverage)
{
  ZoneState result;
  result.zone_id = id;
  result.occupancy = occupancy;
  result.confidence = confidence;
  result.coverage = coverage;
  return result;
}
uamc_interfaces::msg::ZoneObservation zones_with(std::vector<ZoneState> rows)
{
  uamc_interfaces::msg::ZoneObservation result;
  result.meta.valid = true;
  result.header.frame_id = "base_link";
  result.header.stamp.sec = 5;
  result.zones = std::move(rows);
  return result;
}
}

TEST(BasicZoneCoverage, AnAbsentZoneLeavesBasicsEvidenceAlone)
{
  EXPECT_FALSE(uamc::basic_zone_coverage(zones_with({}), "z_cw"));
}
TEST(BasicZoneCoverage, TheRegionChecksRowsReadAsTheyAlwaysDid)
{
  EXPECT_EQ(uamc::basic_zone_coverage(zones_with({row("z_cw", ZoneState::CLEAR, 1.0F, 1.0F)}), "z_cw"), Coverage::Clear);
  EXPECT_EQ(uamc::basic_zone_coverage(zones_with({row("z_cw", ZoneState::OCCUPIED, 1.0F, 1.0F)}), "z_cw"), Coverage::Occupied);
  EXPECT_EQ(uamc::basic_zone_coverage(zones_with({row("z_cw", ZoneState::UNKNOWN, 1.0F, 0.0F)}), "z_cw"), Coverage::Unknown);
}
TEST(BasicZoneCoverage, APartlySeenZeroConfidenceOrDuplicatedZoneIsUnknown)
{
  EXPECT_EQ(uamc::basic_zone_coverage(zones_with({row("z_cw", ZoneState::CLEAR, 1.0F, 0.5F)}), "z_cw"), Coverage::Unknown);
  EXPECT_EQ(uamc::basic_zone_coverage(zones_with({row("z_cw", ZoneState::CLEAR, 0.0F, 1.0F)}), "z_cw"), Coverage::Unknown);
  EXPECT_EQ(uamc::basic_zone_coverage(zones_with({row("z_cw", ZoneState::CLEAR, 1.0F, 1.0F), row("z_cw", ZoneState::CLEAR, 1.0F, 1.0F)}), "z_cw"), Coverage::Unknown);
}

TEST(SignalObservations, OnlyObservationNodeLidarCanReportPartialBayOccupied)
{
  using uamc_assessment::Coverage;
  using uamc_interfaces::msg::ObservationMeta;
  uamc_interfaces::msg::BayObservation bays;
  bays.meta.valid = true;
  bays.meta.source = ObservationMeta::SOURCE_LIDAR;
  bays.meta.source_id = "observation_node";
  auto & bay = bays.bays.emplace_back();
  bay.bay_id = "rear";
  bay.confidence = 1.;
  bay.coverage = .1;
  bay.occupancy = bay.OCCUPIED;
  EXPECT_EQ(uamc::bay_observations(bays, "rear").bay, Coverage::Occupied);
  bay.occupancy = bay.FREE;
  EXPECT_EQ(uamc::bay_observations(bays, "rear").bay, Coverage::Unknown);
  bay.occupancy = bay.OCCUPIED;
  bays.meta.source_id = "another";
  EXPECT_EQ(uamc::bay_observations(bays, "rear").bay, Coverage::Unknown);
}
