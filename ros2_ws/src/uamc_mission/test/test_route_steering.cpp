#include <gtest/gtest.h>

#include <optional>

#include "uamc_mission/route_steering.hpp"

namespace uamc
{
namespace
{
TaskDecision travel()
{
  return {TaskState::Travel, 0.16, std::nullopt, false, std::nullopt};
}

TaskDecision stopped(TaskState state, double frozen)
{
  return {state, 0.0, frozen, false, std::nullopt};
}

// No maneuver owns the path: a constraint handler only.
ArbiterResult lane()
{
  ArbiterResult result;
  Proposal crosswalk;
  crosswalk.handler = "crosswalk";
  result.proposals.push_back(crosswalk);
  return result;
}

ArbiterResult owned_by(const char * handler, std::optional<double> steering)
{
  ArbiterResult result;
  Proposal owner;
  owner.handler = handler;
  owner.kind = HandlerKind::Maneuver;
  owner.owns_path = true;
  owner.steering_rad = steering;
  result.proposals.push_back(owner);
  result.path_owner = handler;
  result.steering_rad = steering.value_or(0.05);
  return result;
}

double value(std::optional<double> steering)
{
  EXPECT_TRUE(steering.has_value());
  return steering.value_or(-99.0);
}
}  // namespace

// D-6: the route path published the live lane or bypass steering during a hold.
TEST(RouteSteering, AHoldPublishesTheSteeringFrozenWhenItBeganNotTheLiveOne)
{
  EXPECT_DOUBLE_EQ(value(route_steering(stopped(TaskState::Hold, 0.20), lane(), 0.05)), 0.20);
  EXPECT_DOUBLE_EQ(
    value(route_steering(stopped(TaskState::Hold, 0.20), owned_by("bypass", -0.10), 0.05)), 0.20);
}

TEST(RouteSteering, AFinishOrAFaultAlsoPublishesTheFrozenSteering)
{
  EXPECT_DOUBLE_EQ(value(route_steering(stopped(TaskState::Finish, 0.12), lane(), 0.05)), 0.12);
  EXPECT_DOUBLE_EQ(value(route_steering(stopped(TaskState::Fault, -0.07), lane(), 0.05)), -0.07);
}

TEST(RouteSteering, AHoldNeedsNoLiveSteering)
{
  EXPECT_DOUBLE_EQ(value(route_steering(stopped(TaskState::Hold, 0.20), lane(), std::nullopt)), 0.20);
}

TEST(RouteSteering, TravelOnTheLanePublishesTheLaneSteering)
{
  EXPECT_DOUBLE_EQ(value(route_steering(travel(), lane(), 0.05)), 0.05);
}

TEST(RouteSteering, TravelWithAManeuverOwningThePathPublishesItsSteeringEvenWithoutALane)
{
  EXPECT_DOUBLE_EQ(value(route_steering(travel(), owned_by("bypass", -0.10), 0.05)), -0.10);
  EXPECT_DOUBLE_EQ(value(route_steering(travel(), owned_by("bypass", -0.10), std::nullopt)), -0.10);
}

// Parking reverses on its own tracker's steering, which the caller passes as the lane value.
TEST(RouteSteering, AnOwnerWithoutItsOwnSteeringIsSteeredByTheLaneValue)
{
  EXPECT_DOUBLE_EQ(value(route_steering(travel(), owned_by("parking", std::nullopt), 0.30)), 0.30);
}

// Review 7.3 item 2: the no-steering hold tests the steering actually used.
TEST(RouteSteering, NoUsableSteeringInTravelIsNone)
{
  EXPECT_FALSE(route_steering(travel(), lane(), std::nullopt));
  EXPECT_FALSE(route_steering(travel(), owned_by("parking", std::nullopt), std::nullopt));
}
}  // namespace uamc
