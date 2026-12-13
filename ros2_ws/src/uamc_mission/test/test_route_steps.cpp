#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "uamc_mission/route_steps.hpp"

namespace uamc
{
namespace
{
std::vector<std::string> kinds(const std::vector<RouteStep> & steps)
{
  std::vector<std::string> result;
  for (const auto & step : steps) {result.push_back(step.kind);}
  return result;
}
}  // namespace

TEST(RouteSequence, TheHandlersRunInRouteOrderWithEachCrosswalkBoundToItsOwnCrossing)
{
  const auto sequence = route_sequence({"crosswalk", "signal", "roundabout", "parking"}, {
    {"parking", 0, 20.0}, {"crosswalk", 0, 1.0}, {"signal", 0, 1.4},
    {"crosswalk", 2, 25.0}, {"roundabout", 0, 8.0}, {"crosswalk", 1, 12.0}});
  EXPECT_EQ(kinds(sequence),
    (std::vector<std::string>{"crosswalk", "signal", "roundabout", "crosswalk", "parking"}));
  // The crosswalk beyond the bay lies after the parking finish: the run never reaches it.
  EXPECT_EQ(sequence[0].binding, 0U);
  EXPECT_EQ(sequence[3].binding, 1U);
}

TEST(RouteSequence, AStepThatHoldsShortOfTheFeatureBeforeItIsLiveWithIt)
{
  // The signal line lies just past a crosswalk, so the signal holds short of that crosswalk (at its
  // near edge, 1.0): the signal must be live before the crosswalk hands on there, or the car would
  // be at the crosswalk before the signal could hold it.
  const auto sequence = route_sequence({"crosswalk", "signal", "roundabout"}, {
    {"crosswalk", 0, 1.0}, {"signal", 0, 1.4, 1.0}, {"roundabout", 0, 8.0}});
  ASSERT_EQ(sequence.size(), 3U);
  EXPECT_FALSE(sequence[0].with_previous);
  EXPECT_TRUE(sequence[1].with_previous);
  EXPECT_FALSE(sequence[2].with_previous);
  // A step whose stop point is its own line, or with nothing before it, starts alone.
  const auto alone = route_sequence({"signal", "route_finish"}, {
    {"crosswalk", 0, 1.0}, {"signal", 0, 1.4, 1.0}, {"route_finish", 0, 6.0}});
  EXPECT_FALSE(alone[0].with_previous);
  EXPECT_FALSE(alone[1].with_previous);
}

TEST(RouteSequence, ARouteEndFinishComesLastAndUnlistedKindsAreLeftOut)
{
  // The signal task does not yield to crosswalks: a crosswalk on its route binds no handler.
  const auto sequence = route_sequence({"signal", "route_finish"}, {
    {"route_finish", 0, 6.0}, {"crosswalk", 0, 1.0}, {"signal", 0, 1.4}});
  EXPECT_EQ(kinds(sequence), (std::vector<std::string>{"signal", "route_finish"}));
}
}  // namespace uamc
