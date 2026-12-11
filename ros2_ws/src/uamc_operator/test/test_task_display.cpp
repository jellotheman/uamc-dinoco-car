#include <string>

#include "gtest/gtest.h"
#include "task_display.hpp"

namespace uamc
{
namespace
{
using namespace uamc_interfaces::msg;

bool has(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

builtin_interfaces::msg::Time at(double seconds)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(seconds);
  stamp.nanosec = static_cast<uint32_t>((seconds - stamp.sec) * 1e9);
  return stamp;
}

TEST(TaskDisplay, EveryPanelSaysNoDataWhenItsTopicNeverArrived)
{
  // An older recording has none of these topics; nothing may throw or show a stale default.
  EXPECT_EQ(task_text(nullptr, Freshness::Never), "Task: no data");
  EXPECT_EQ(decision_text(nullptr, Freshness::Never), "Decision: no data");
  EXPECT_EQ(progress_text(nullptr, Freshness::Never), "Route progress: no data");
  EXPECT_EQ(signals_text(nullptr, Freshness::Never, 0), "Signals: no data");
  EXPECT_EQ(LandmarkLog().text(0), "Landmark passes: none yet");
  TaskState message;
  EXPECT_EQ(task_text(&message, Freshness::Never), "Task: no data");
}

TEST(TaskDisplay, TaskStateShowsHandlerPhaseStateReasonAndEpoch)
{
  TaskState message;
  message.task_id = "obstacle_stop";
  message.handler = "stop_line";
  message.phase = "APPROACH";
  message.state = TaskState::STATE_HOLD;
  message.hold = true;
  message.epoch = 7;
  message.reason = "red light at sl_junction_south";
  const auto text = task_text(&message, Freshness::Current);
  EXPECT_TRUE(has(text, "handler stop_line")) << text;
  EXPECT_TRUE(has(text, "phase APPROACH")) << text;
  EXPECT_TRUE(has(text, "State hold (hold commanded)")) << text;
  EXPECT_TRUE(has(text, "epoch 7")) << text;
  EXPECT_TRUE(has(text, "Reason: red light at sl_junction_south")) << text;
  EXPECT_FALSE(has(text, "stale"));
  EXPECT_FALSE(has(text, "reverse"));
  message.reverse_allowed = true;
  EXPECT_TRUE(has(task_text(&message, Freshness::Current), "reverse allowed"));
  EXPECT_TRUE(has(task_text(&message, Freshness::Stale), "(stale) Task obstacle_stop"));
}

TEST(TaskDisplay, EmptyFieldsReadAsDashes)
{
  const TaskState empty;
  const auto text = task_text(&empty, Freshness::Current);
  EXPECT_TRUE(has(text, "handler -")) << text;
  EXPECT_TRUE(has(text, "Reason: -")) << text;
}

TEST(TaskDisplay, DecisionShowsCapHoldPathOwnerReasonAndProposals)
{
  DecisionRecord message;
  message.speed_capped = true;
  message.speed_cap_mps = 0.25;
  message.cap_owner = "roundabout";
  message.hold = true;
  message.hold_owner = "stop_line";
  message.path_owner = "lane";
  message.reference_source = "course";
  message.reason = "hold wins";
  HandlerProposal slow;
  slow.handler_id = "roundabout";
  slow.has_speed_cap = true;
  slow.speed_cap_mps = 0.25;
  slow.feature_id = "rb1";
  HandlerProposal stop;
  stop.handler_id = "stop_line";
  stop.hold = true;
  message.proposals = {slow, stop};
  const auto text = decision_text(&message, Freshness::Current);
  EXPECT_TRUE(has(text, "Speed cap 0.25 m/s from roundabout")) << text;
  EXPECT_TRUE(has(text, "Hold yes, stop_line")) << text;
  EXPECT_TRUE(has(text, "Path owner lane  |  reference course")) << text;
  EXPECT_TRUE(has(text, "2 proposals")) << text;
  EXPECT_TRUE(has(text, "roundabout: cap 0.25 m/s (rb1)")) << text;
  EXPECT_TRUE(has(text, "stop_line: no cap, hold")) << text;
  EXPECT_TRUE(has(text, "Reason: hold wins")) << text;

  const DecisionRecord nothing;
  const auto free = decision_text(&nothing, Freshness::Current);
  EXPECT_TRUE(has(free, "Speed cap none  |  Hold no")) << free;
  EXPECT_TRUE(has(free, "0 proposals")) << free;
}

TEST(TaskDisplay, ProgressShowsEdgeSCorrectionAgeAndSnaps)
{
  RouteProgress message;
  message.route_id = "r1";
  message.status = RouteProgress::LOCALISED;
  message.edge_id = "1073";
  message.s_m = 0.32;
  message.route_s_m = 4.1;
  message.correction_stamp = at(10.0);
  message.correction_age_s = 1.25;
  message.correction_size_m = 0.05;
  message.correction_landmark_id = "sl_junction_south";
  message.snaps_accepted = 3;
  message.snaps_rejected = 1;
  auto text = progress_text(&message, Freshness::Current);
  EXPECT_TRUE(has(text, "localised")) << text;
  EXPECT_TRUE(has(text, "Edge 1073  s 0.32 m  |  along route 4.10 m")) << text;
  EXPECT_TRUE(has(text, "Last correction 1.2 s ago (0.05 m at sl_junction_south)")) << text;
  EXPECT_TRUE(has(text, "snaps 3 accepted, 1 rejected")) << text;
  EXPECT_FALSE(has(text, "Offset"));

  message.d_valid = true;
  message.d_m = -0.04;
  message.psi_valid = true;
  message.psi_rad = 0.1;
  message.status = RouteProgress::LOST;
  message.reason = "first snap rejected";
  text = progress_text(&message, Freshness::Current);
  EXPECT_TRUE(has(text, "Offset -0.04 m left  |  heading error 0.10 rad")) << text;
  EXPECT_TRUE(has(text, "lost")) << text;
  EXPECT_TRUE(has(text, "Reason: first snap rejected")) << text;

  const RouteProgress fresh;
  EXPECT_TRUE(has(progress_text(&fresh, Freshness::Current), "No correction yet"));
}

TEST(TaskDisplay, SignalsShowEachMovementWithItsSourceAndAge)
{
  SignalObservation message;
  message.meta.source = ObservationMeta::SOURCE_TRUTH;
  message.meta.source_id = "truth_observer";
  message.meta.valid = true;
  SignalState red;
  red.movement_id = "tl_junction_to_50";
  red.signal_id = "tl_junction";
  red.state = SignalState::RED;
  red.state_since = at(10.0);
  SignalState unknown = red;
  unknown.movement_id = "tl_junction_to_54";
  unknown.state = SignalState::UNKNOWN;
  unknown.state_since = at(0.0);
  message.signals = {red, unknown};
  const auto text = signals_text(&message, Freshness::Current, 14'500'000'000LL);
  EXPECT_TRUE(has(text, "Signals from truth (truth_observer)")) << text;
  EXPECT_TRUE(has(text, "tl_junction_to_50 (tl_junction): red for 4.5 s")) << text;
  EXPECT_TRUE(has(text, "tl_junction_to_54 (tl_junction): unknown")) << text;
  EXPECT_FALSE(has(text, "unknown for")) << text;  // no stamp, no age

  // Nothing in view is stated, not left blank; a source that says it is invalid is flagged.
  message.signals.clear();
  EXPECT_TRUE(has(signals_text(&message, Freshness::Current, 0), "No signal in view"));
  message.meta.valid = false;
  message.meta.reason = "camera dark";
  EXPECT_TRUE(has(signals_text(&message, Freshness::Current, 0), "invalid: camera dark"));
  message.meta.source = ObservationMeta::SOURCE_CAMERA;
  message.meta.source_id = "observation_node";
  EXPECT_TRUE(has(signals_text(&message, Freshness::Stale, 0), "(stale) Signals from camera"));
}

TEST(TaskDisplay, SignalStatesAreKeyedByHeadAndIgnoreAnInvalidSource)
{
  SignalObservation message;
  message.meta.valid = true;
  SignalState first;
  first.signal_id = "tl_junction";
  first.state = SignalState::UNKNOWN;
  SignalState second = first;
  second.state = SignalState::GREEN;
  SignalState third = first;
  third.state = SignalState::RED;
  message.signals = {first, second, third};
  const auto states = signal_states(message);
  ASSERT_EQ(states.size(), 1u);
  EXPECT_EQ(states.at("tl_junction"), SignalState::GREEN);
  message.meta.valid = false;
  EXPECT_TRUE(signal_states(message).empty());
}

TEST(TaskDisplay, LandmarkLogKeepsOnlyCrossingsNewestFirstAndBounded)
{
  LandmarkLog log(2);
  LandmarkEvent seen;
  seen.landmark_id = "sign_x";
  seen.event = LandmarkEvent::EVENT_OBSERVED;
  log.add(seen);
  EXPECT_EQ(log.size(), 0u);

  LandmarkEvent crossed;
  crossed.event = LandmarkEvent::EVENT_CROSSED;
  crossed.meta.source = ObservationMeta::SOURCE_TRUTH;
  crossed.header.stamp = at(5.0);
  crossed.kind = LandmarkEvent::KIND_STOP_LINE;
  crossed.landmark_id = "sl_junction_south";
  log.add(crossed);
  crossed.header.stamp = at(8.0);
  crossed.kind = LandmarkEvent::KIND_SIGN;
  crossed.landmark_id = "sign_roundabout_318";
  log.add(crossed);
  crossed.header.stamp = at(9.0);
  crossed.kind = LandmarkEvent::KIND_BAY;
  crossed.landmark_id.clear();
  log.add(crossed);

  EXPECT_EQ(log.size(), 2u);
  const auto text = log.text(10'000'000'000LL);
  EXPECT_FALSE(has(text, "sl_junction_south")) << text;  // pushed out by the bound
  const auto newest = text.find("unassociated bay");
  const auto older = text.find("sign_roundabout_318 (sign)");
  ASSERT_NE(newest, std::string::npos) << text;
  ASSERT_NE(older, std::string::npos) << text;
  EXPECT_LT(newest, older);
  EXPECT_TRUE(has(text, "1.0 s ago  [truth]")) << text;
  log.clear();
  EXPECT_EQ(log.size(), 0u);
}
}  // namespace
}  // namespace uamc
