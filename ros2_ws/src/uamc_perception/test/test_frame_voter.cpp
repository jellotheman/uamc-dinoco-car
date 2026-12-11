// Frame voting: signs 3 of 5, pedestrians and obstacle cars 2 of 3 (T8b, D5).
#include "gtest/gtest.h"

#include "frame_voter.hpp"

namespace uamc::observation
{
namespace
{

const Vote * find(const std::vector<Vote> & votes, const std::string & key)
{
  for (const auto & v : votes) {
    if (v.key == key) {return &v;}
  }
  return nullptr;
}

TEST(FrameVoter, SignNeedsThreeOfFive)
{
  FrameVoter voter({5, 3});
  EXPECT_FALSE(find(voter.push({{"stop", 0.9, 0}}), "stop")->confirmed);
  EXPECT_FALSE(find(voter.push({{"stop", 0.8, 0}}), "stop")->confirmed);
  const auto third = voter.push({{"stop", 0.7, 0}});
  ASSERT_NE(find(third, "stop"), nullptr);
  EXPECT_TRUE(find(third, "stop")->confirmed);
  EXPECT_EQ(find(third, "stop")->votes, 3);
  EXPECT_EQ(find(third, "stop")->window, 5);
  EXPECT_NEAR(find(third, "stop")->confidence, 0.8, 1e-9);
}

TEST(FrameVoter, GapsInsideTheWindowStillCount)
{
  FrameVoter voter({5, 3});
  voter.push({{"stop", 0.9, 0}});
  voter.push({});
  voter.push({{"stop", 0.9, 0}});
  voter.push({});
  const auto votes = voter.push({{"stop", 0.9, 0}});
  EXPECT_TRUE(find(votes, "stop")->confirmed);
  EXPECT_EQ(find(votes, "stop")->votes, 3);
}

TEST(FrameVoter, AFrameThatLeavesTheWindowNoLongerCounts)
{
  FrameVoter voter({5, 3});
  voter.push({{"stop", 0.9, 0}});
  voter.push({{"stop", 0.9, 0}});
  voter.push({{"stop", 0.9, 0}});  // confirmed here
  voter.push({});
  voter.push({});
  const auto votes = voter.push({});  // the first stop frame has left the window
  ASSERT_NE(find(votes, "stop"), nullptr);
  EXPECT_EQ(find(votes, "stop")->votes, 2);
  EXPECT_FALSE(find(votes, "stop")->confirmed);
  EXPECT_FALSE(find(votes, "stop")->present);
  voter.push({});
  EXPECT_EQ(find(voter.push({}), "stop"), nullptr);  // gone from the window altogether
}

TEST(FrameVoter, PedestrianNeedsTwoOfThree)
{
  FrameVoter voter({3, 2});
  EXPECT_FALSE(find(voter.push({{"pedestrian", 0.6, 0}}), "pedestrian")->confirmed);
  EXPECT_TRUE(find(voter.push({{"pedestrian", 0.6, 0}}), "pedestrian")->confirmed);
}

TEST(FrameVoter, SingleFalsePositiveIsNeverConfirmed)
{
  FrameVoter voter({5, 3});
  EXPECT_FALSE(find(voter.push({{"stop", 0.95, 0}}), "stop")->confirmed);
  for (int i = 0; i < 6; ++i) {
    for (const auto & v : voter.push({})) {EXPECT_FALSE(v.confirmed);}
  }
}

TEST(FrameVoter, KeysVoteIndependently)
{
  FrameVoter voter({5, 3});
  for (int i = 0; i < 3; ++i) {voter.push({{"stop", 0.9, 0}, {"parking", 0.5, 1}});}
  voter.push({{"stop", 0.9, 0}});
  const auto votes = voter.push({{"stop", 0.9, 0}});
  EXPECT_TRUE(find(votes, "stop")->confirmed);
  EXPECT_EQ(find(votes, "parking")->votes, 3);  // still within the last five frames
  EXPECT_FALSE(find(votes, "parking")->present);
}

TEST(FrameVoter, SeveralHitsOfOneKeyInAFrameCountOnceAndTheBestIsNamed)
{
  FrameVoter voter({3, 2});
  const auto first = voter.push({{"stop", 0.3, 4}, {"stop", 0.9, 7}});
  EXPECT_EQ(find(first, "stop")->votes, 1);
  EXPECT_EQ(find(first, "stop")->index, 7u);
  EXPECT_NEAR(find(first, "stop")->confidence, 0.9, 1e-9);
}

TEST(FrameVoter, ResetForgetsEverything)
{
  FrameVoter voter({3, 2});
  voter.push({{"stop", 0.9, 0}});
  voter.reset();
  const auto votes = voter.push({{"stop", 0.9, 0}});
  EXPECT_EQ(find(votes, "stop")->votes, 1);
}

TEST(FrameVoter, ABadRuleIsClamped)
{
  FrameVoter voter({0, 9});
  EXPECT_GE(voter.rule().window, 1);
  EXPECT_LE(voter.rule().required, voter.rule().window);
  EXPECT_GE(voter.rule().required, 1);
  EXPECT_TRUE(find(voter.push({{"stop", 0.9, 0}}), "stop")->confirmed);
}

}  // namespace
}  // namespace uamc::observation
