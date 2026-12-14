// The task state's epoch, as the motion authority orders it: within one epoch the handler, phase
// and hold never change (`order_task_state` rejects a state that changes one of them in place).
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "task_state_publisher.hpp"

namespace uamc
{
namespace
{
struct Ros
{
  Ros() {rclcpp::init(0, nullptr);}
  ~Ros() {rclcpp::shutdown();}
};

TEST(TaskStatePublisher, ANewHandlerStartsANewEpochEvenWithTheSamePhaseAndHold)
{
  // T12: a route task hands over from one handler to the next (crosswalk, then signal) with
  // phase 0 and no hold on both sides.
  Ros ros;
  auto node = std::make_shared<rclcpp::Node>("task_state_publisher_test");
  const CourseContext course;
  TaskStatePublisher publisher(*node, "intermediate", course);
  std::vector<uamc_interfaces::msg::TaskState> received;
  auto sub = node->create_subscription<uamc_interfaces::msg::TaskState>(
    "/mission/task_state", 10, [&](const uamc_interfaces::msg::TaskState & m) {received.push_back(m);});
  publisher.start();
  const ArbiterResult arbiter = arbitrate({}, 0.0, 0.0);
  const char * handlers[] = {"crosswalk", "crosswalk", "signal", "signal"};
  int tick = 1;
  for (const auto * handler : handlers) {
    TaskStatePublisher::State state;
    state.handler = handler;
    publisher.publish(rclcpp::Time(tick++ * 30'000'000LL), state, arbiter, uamc::task::Source::CourseReference);
  }
  for (int spin = 0; spin < 300 && received.size() < 4; ++spin) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(received.size(), 4U);
  EXPECT_EQ(received[0].epoch, received[1].epoch);
  EXPECT_EQ(received[2].epoch, received[1].epoch + 1);
  EXPECT_EQ(received[3].epoch, received[2].epoch);
  EXPECT_EQ(rclcpp::Time(received[2].epoch_since), rclcpp::Time(received[2].header.stamp));
}
TEST(TaskStatePublisher, TheSourceReasonFollowsTheStateReasonInTheRecordOnly)
{
  // B8: a route task with lane spans records why its source steers; the task state is unchanged.
  Ros ros;
  auto node = std::make_shared<rclcpp::Node>("task_state_publisher_source_test");
  const CourseContext course;
  TaskStatePublisher publisher(*node, "intermediate", course);
  std::vector<uamc_interfaces::msg::TaskState> states;
  std::vector<uamc_interfaces::msg::DecisionRecord> records;
  auto state_sub = node->create_subscription<uamc_interfaces::msg::TaskState>(
    "/mission/task_state", 10, [&](const uamc_interfaces::msg::TaskState & m) {states.push_back(m);});
  auto record_sub = node->create_subscription<uamc_interfaces::msg::DecisionRecord>(
    "/mission/decision_record", 10,
    [&](const uamc_interfaces::msg::DecisionRecord & m) {records.push_back(m);});
  publisher.start();
  const ArbiterResult arbiter = arbitrate({}, 0.0, 0.0);
  TaskStatePublisher::State state;
  state.handler = "route_finish";
  state.reason = "Following the route";
  publisher.publish(rclcpp::Time(30'000'000LL), state, arbiter, uamc::task::Source::CourseReference,
    "Lane observation stale: steering by the course reference");
  publisher.publish(rclcpp::Time(60'000'000LL), state, arbiter, uamc::task::Source::LaneTracker);
  for (int spin = 0; spin < 300 && (records.size() < 2 || states.size() < 2); ++spin) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(records.size(), 2U);
  ASSERT_EQ(states.size(), 2U);
  EXPECT_EQ(records[0].reference_source, "course_reference");
  EXPECT_EQ(records[0].reason,
    "Following the route (Lane observation stale: steering by the course reference)");
  EXPECT_EQ(states[0].reason, "Following the route");
  EXPECT_EQ(records[1].reference_source, "lane_tracker");
  EXPECT_EQ(records[1].reason, "Following the route");
}
}  // namespace
}  // namespace uamc
