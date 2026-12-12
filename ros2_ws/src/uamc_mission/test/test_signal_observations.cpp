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

TEST(SignalObservations, RingIsClearOrOccupiedOnlyWhenFullyObserved)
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
  auto result = uamc::ring_observations(zones, "ring");
  EXPECT_EQ(result.ring, uamc_assessment::Coverage::Occupied);
  EXPECT_EQ(result.ring_stamp_ns, 7'000'000'000);
  zones.zones[0].occupancy = ring.CLEAR;
  EXPECT_EQ(uamc::ring_observations(zones, "ring").ring, uamc_assessment::Coverage::Clear);
  zones.zones[0].coverage = 0.8;
  EXPECT_EQ(uamc::ring_observations(zones, "ring").ring, uamc_assessment::Coverage::Unknown);
  EXPECT_EQ(uamc::ring_observations(zones, "other").ring, uamc_assessment::Coverage::Unknown);
}
