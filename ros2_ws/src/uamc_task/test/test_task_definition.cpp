#include "gtest/gtest.h"
#include "uamc_task/task_definition.hpp"

namespace
{
using namespace uamc::task;

TEST(TaskDefinition, QualificationRequiresOnlyTheScanAndTheLaneSource)
{
  const auto * task = find_task("obstacle_stop");
  ASSERT_NE(task, nullptr);
  EXPECT_TRUE(task->requires_input(Input::Scan));
  EXPECT_FALSE(task->requires_input(Input::CourseFeatures));
  EXPECT_FALSE(task->requires_input(Input::TaskState));
  EXPECT_TRUE(task->has_reference_source("lane_tracker"));
  EXPECT_TRUE(task->state_sources.empty());
  EXPECT_EQ(task->finish.kind, FinishKind::ObstacleBand);
  EXPECT_FALSE(task->finish.needs_finish_state);
  EXPECT_FALSE(task->reverse_allowed);
}

TEST(TaskDefinition, BasicAddsCourseFeaturesAndAJoinedTaskState)
{
  const auto * task = find_task("basic_heat");
  ASSERT_NE(task, nullptr);
  EXPECT_TRUE(task->requires_input(Input::Scan));
  EXPECT_TRUE(task->requires_input(Input::CourseFeatures));
  EXPECT_TRUE(task->requires_input(Input::TaskState));
  EXPECT_EQ(task->state_sources, (std::vector<std::string>{"camera", "scan"}));
  EXPECT_EQ(task->finish.kind, FinishKind::MarkerBand);
  EXPECT_TRUE(task->finish.needs_finish_state);
  EXPECT_FALSE(task->reverse_allowed);
}

TEST(TaskDefinition, FinishBandsKeepTheOriginalDefaultsAndAreInclusive)
{
  const auto & qualification = find_task("obstacle_stop")->finish;
  EXPECT_DOUBLE_EQ(qualification.near_m, 0.12);
  EXPECT_DOUBLE_EQ(qualification.far_m, 0.32);
  EXPECT_TRUE(qualification.contains(0.12));
  EXPECT_TRUE(qualification.contains(0.32));
  EXPECT_FALSE(qualification.contains(0.119));
  const auto & basic = find_task("basic_heat")->finish;
  EXPECT_DOUBLE_EQ(basic.near_m, 0.44);
  EXPECT_DOUBLE_EQ(basic.far_m, 0.62);
  EXPECT_TRUE(basic.contains(0.5));
  EXPECT_FALSE(basic.contains(0.63));
}

TEST(TaskDefinition, UnknownTaskAndSourceAreRefused)
{
  EXPECT_EQ(find_task("parking"), nullptr);
  EXPECT_FALSE(find_task("basic_heat")->has_reference_source("course_reference"));
}

// Motion authority and the stopping assessment both ask the definition whether a request's source
// is declared, so a task that steers from a source other than the lane is data, not a code path.
TEST(TaskDefinition, ATaskMayDeclareASourceOtherThanTheLane)
{
  TaskDefinition junction;
  junction.reference_sources = {"lane_tracker", "course_reference"};
  EXPECT_TRUE(junction.has_reference_source("course_reference"));
  EXPECT_TRUE(junction.has_reference_source("lane_tracker"));
  EXPECT_FALSE(junction.has_reference_source("parking_arc"));
  TaskDefinition arc_only;
  arc_only.reference_sources = {"parking_arc"};
  EXPECT_FALSE(arc_only.has_reference_source("lane_tracker"));
}

TEST(FinishRule, TheBandIsDataAndBothEndsAreInclusive)
{
  FinishRule rule;
  rule.near_m = 1.0;
  rule.far_m = 2.0;
  EXPECT_TRUE(rule.contains(1.0));
  EXPECT_TRUE(rule.contains(2.0));
  EXPECT_FALSE(rule.contains(0.99));
  EXPECT_FALSE(rule.contains(2.01));
}
}  // namespace
