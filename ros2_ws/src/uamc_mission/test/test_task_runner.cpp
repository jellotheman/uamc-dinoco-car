#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_mission/task_runner.hpp"

namespace uamc
{
namespace
{
// A task's evidence, reduced to what the fake handlers read.
struct FakeEvidence
{
  bool done{false};
  const char * fault{nullptr};
  HoldDirective hold{HoldDirective::ReleaseWhenStopped};
  bool claim_path{false};
};

class FakeHandler : public RuleHandler<FakeEvidence>
{
public:
  FakeHandler(std::string id, double start_m, std::vector<double> & starts)
  : id_(std::move(id))
  {
    starts.push_back(start_m);
  }
  const char * id() const override {return id_.c_str();}
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const FakeEvidence & evidence) override
  {
    last_input = input;
    Proposal proposal;
    proposal.handler = id_;
    proposal.hold = evidence.hold;
    proposal.owns_path = evidence.claim_path;
    proposal.narrative = {"driving", id_.c_str()};
    proposal.fault = evidence.fault;
    done_ = evidence.done;
    return proposal;
  }
  bool done() const override {return done_;}
  HandlerInput last_input{};

private:
  std::string id_;
  bool done_{false};
};

// A handler of its own concrete type, to find among the live ones.
class MarkedHandler : public FakeHandler
{
public:
  using FakeHandler::FakeHandler;
};

struct FakeRun
{
  explicit FakeRun(std::vector<std::string> script)
  : runner("Fake", std::move(script),
      [this](std::string_view kind, double start_m, std::size_t step)
      -> std::unique_ptr<RuleHandler<FakeEvidence>> {
        if (kind != "a" && kind != "b") {return nullptr;}
        steps.push_back(step);
        return std::make_unique<FakeHandler>(std::string(kind), start_m, starts);
      },
      0.16, 0.015, 0.45) {}

  TaskRunner<FakeEvidence>::Tick tick(
    double along_m, FakeEvidence evidence = {}, const char * lost = nullptr)
  {
    now_ns += 100'000'000;
    return runner.tick(
      now_ns, std::nullopt, along_m, evidence, MeasuredMotion{now_ns, 0.1}, 0.05, lost);
  }

  std::vector<double> starts;
  std::vector<std::size_t> steps;
  std::int64_t now_ns{0};
  TaskRunner<FakeEvidence> runner;
};

class StandingHandler : public RuleHandler<FakeEvidence>
{
public:
  const char * id() const override {return "zone";}
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput &, const FakeEvidence &) override
  {
    Proposal p; p.handler = id(); p.speed_cap_mps = 0.1; return p;
  }
  bool done() const override {return false;}
};

TEST(TaskRunner, AStandingHandlerProposesAcrossTheSequence)
{
  FakeRun run({"a", "b"});
  run.runner.add_standing(std::make_unique<StandingHandler>());
  Proposal adapter; adapter.handler = "adapter";
  for (int i = 0; i < 3; ++i) {
    run.now_ns += 100'000'000;
    const auto tick = run.runner.tick(run.now_ns, std::nullopt, 0.0, FakeEvidence{i == 1},
      MeasuredMotion{run.now_ns, 0.1}, 0.0, nullptr, adapter);
    ASSERT_EQ(tick.arbiter.proposals.size(), 3U);
    EXPECT_EQ(tick.arbiter.proposals[0].handler, i == 2 ? "b" : "a");
    EXPECT_EQ(tick.arbiter.proposals[1].handler, "zone");
    EXPECT_EQ(tick.arbiter.proposals[2].handler, "adapter");
  }
}

TEST(TaskRunner, AStandingHandlerIsNotTheSequence)
{
  FakeRun run({"a"});
  run.runner.add_standing(std::make_unique<StandingHandler>());
  const auto end = run.tick(1.0, {true});
  EXPECT_STREQ(end.fault_reason, "The Fake handler list ended before the finish");
  EXPECT_STREQ(run.tick(1.1).fault_reason, "The Fake handler list ended before the finish");
}

TEST(TaskRunner, RefusesAnEmptyOrUnknownHandlerList)
{
  EXPECT_THROW(FakeRun({}), std::invalid_argument);
  EXPECT_THROW(FakeRun({"a", "z"}), std::invalid_argument);
}

TEST(TaskRunner, ActivatesTheNextHandlerWhereTheLastHandedOn)
{
  FakeRun run({"a", "b"});
  ASSERT_STREQ(run.runner.live().id(), "a");
  const auto travel = run.tick(0.4);
  EXPECT_EQ(travel.outcome.state, TaskState::Travel);
  EXPECT_DOUBLE_EQ(travel.outcome.speed_mps, 0.16);
  EXPECT_DOUBLE_EQ(travel.arbiter.steering_rad, 0.05);
  EXPECT_EQ(travel.fault_reason, nullptr);

  run.tick(1.25, {true});
  EXPECT_STREQ(run.runner.live().id(), "b");
  // Validation built one of each kind at 0, then "a" at 0 and "b" where "a" handed on.
  EXPECT_EQ(run.starts, (std::vector<double>{0.0, 0.0, 0.0, 1.25}));
}

TEST(TaskRunner, AnEntryThatJoinsThePreviousOneIsLiveWithIt)
{
  // A route task's signal that holds short of the crosswalk before it: both live at once, and the
  // signal stays when the crosswalk hands on.
  std::vector<double> starts;
  TaskRunner<FakeEvidence> runner("Fake", {"a", "b", "a"},
    [&](std::string_view kind, double start_m, std::size_t) {
      return std::make_unique<FakeHandler>(std::string(kind), start_m, starts);
    }, 0.16, 0.015, 0.45, {false, true, false});
  std::int64_t now = 0;
  const auto tick = [&](double along, FakeEvidence evidence = {}) {
      now += 100'000'000;
      return runner.tick(now, std::nullopt, along, evidence, MeasuredMotion{now, 0.1}, 0.0);
    };
  const auto both = tick(0.2);
  ASSERT_EQ(both.arbiter.proposals.size(), 2U);
  EXPECT_EQ(both.arbiter.proposals[0].handler, "a");
  EXPECT_EQ(both.arbiter.proposals[1].handler, "b");
  // Either one holding holds the car.
  EXPECT_EQ(tick(0.3, {false, nullptr, HoldDirective::Wait}).outcome.state, TaskState::Hold);
  // Both hand on at once here (the fake reads one evidence); the third entry starts alone.
  tick(1.0, {true});
  const auto third = tick(1.1);
  ASSERT_EQ(third.arbiter.proposals.size(), 1U);
  EXPECT_STREQ(runner.live().id(), "a");
}

TEST(TaskRunner, LiveAsSearchesEveryLiveHandlerAndIsNullAfterAFault)
{
  std::vector<double> starts;
  TaskRunner<FakeEvidence> runner("Fake", {"a", "b"},
    [&](std::string_view kind, double start_m, std::size_t) -> std::unique_ptr<RuleHandler<FakeEvidence>> {
      if (kind == "b") {return std::make_unique<MarkedHandler>(std::string(kind), start_m, starts);}
      return std::make_unique<FakeHandler>(std::string(kind), start_m, starts);
    }, 0.16, 0.015, 0.45, {false, true});
  // The first live handler is "a"; the marked one is the second, and is still found.
  EXPECT_STREQ(runner.live().id(), "a");
  ASSERT_NE(runner.live_as<MarkedHandler>(), nullptr);
  EXPECT_STREQ(runner.live_as<MarkedHandler>()->id(), "b");
  EXPECT_NE(runner.live_as<FakeHandler>(), nullptr);
  std::int64_t now = 100'000'000;
  runner.tick(now, std::nullopt, 0.2, {false, "boom"}, MeasuredMotion{now, 0.1}, 0.0);
  EXPECT_EQ(runner.live_as<MarkedHandler>(), nullptr);
}

TEST(TaskRunner, RefusesAJoinListThatDoesNotMatchTheScript)
{
  std::vector<double> starts;
  const auto factory = [&](std::string_view kind, double start_m, std::size_t) {
      return std::make_unique<FakeHandler>(std::string(kind), start_m, starts);
    };
  EXPECT_THROW(TaskRunner<FakeEvidence>("Fake", {"a", "b"}, factory, 0.16, 0.015, 0.45, {true}),
    std::invalid_argument);
  EXPECT_THROW(TaskRunner<FakeEvidence>("Fake", {"a", "b"}, factory, 0.16, 0.015, 0.45, {true, false}),
    std::invalid_argument);
}

TEST(TaskRunner, TheFactoryIsToldWhichEntryOfTheListItMakes)
{
  // A route task lists one kind more than once (a crosswalk before and after the junction): the
  // factory binds each entry to its own feature by the entry's place in the list.
  FakeRun run({"a", "b", "a"});
  run.tick(1.0, {true});
  run.tick(2.0, {true});
  ASSERT_STREQ(run.runner.live().id(), "a");
  // Validation asked for every entry, then the run activated them one after another.
  EXPECT_EQ(run.steps, (std::vector<std::size_t>{0, 1, 2, 0, 1, 2}));
}

TEST(TaskRunner, AnExhaustedListFaultsTheRunForGood)
{
  FakeRun run({"a"});
  const auto end = run.tick(2.0, {true});
  EXPECT_STREQ(end.fault_reason, "The Fake handler list ended before the finish");
  const auto later = run.tick(2.1);
  EXPECT_STREQ(later.fault_reason, "The Fake handler list ended before the finish");
  ASSERT_EQ(later.arbiter.proposals.size(), 1u);
  EXPECT_EQ(later.arbiter.proposals[0].handler, "run");
  EXPECT_EQ(later.outcome.state, TaskState::Fault);
}

TEST(TaskRunner, LatchesTheFirstFaultFromAHandlerTheArbiterOrTheAdapter)
{
  FakeRun handler({"a"});
  EXPECT_STREQ(handler.tick(0.1, {false, "rule broken"}).fault_reason, "rule broken");
  EXPECT_STREQ(handler.tick(0.2, {}, "evidence lost").fault_reason, "rule broken");

  FakeRun path({"a"});
  EXPECT_STREQ(
    path.tick(0.1, {false, nullptr, HoldDirective::ReleaseWhenStopped, true}).fault_reason,
    "Conflicting rule handler path ownership");

  FakeRun adapter({"a"});
  const auto lost = adapter.tick(0.1, {}, "evidence lost");
  EXPECT_STREQ(lost.fault_reason, "evidence lost");
  EXPECT_EQ(lost.outcome.state, TaskState::Fault);
  EXPECT_EQ(lost.outcome.fault, TaskFault::RequiredEvidenceLost);
}

TEST(TaskRunner, HandlersSeeTheHoldInForceAndTheirPosition)
{
  FakeRun run({"a"});
  run.tick(0.3, {false, nullptr, HoldDirective::Wait});
  const auto & handler = static_cast<const FakeHandler &>(run.runner.live());
  EXPECT_FALSE(handler.last_input.hold_started_ns);
  run.tick(0.3, {false, nullptr, HoldDirective::Wait});
  EXPECT_EQ(handler.last_input.hold_started_ns, 100'000'000);
  EXPECT_DOUBLE_EQ(handler.last_input.along_track_m, 0.3);
}

// S-16: a standing proposal from the task adapter joins the arbiter after the live handlers, so its
// hold and reason are recorded; ties still go to the handlers.
TEST(TaskRunner, AStandingProposalJoinsAfterTheHandlersAndCanHoldWithItsReason)
{
  Proposal standing;
  standing.handler = "lane_obstacle";
  standing.hold = HoldDirective::Wait;
  standing.narrative = {"waiting_obstacle", "Obstacle in the lane outside a bypass stretch"};

  FakeRun run({"a"});
  run.now_ns += 100'000'000;
  const auto alone = run.runner.tick(run.now_ns, std::nullopt, 1.0, FakeEvidence{},
    MeasuredMotion{run.now_ns, 0.1}, 0.05, nullptr, standing);
  EXPECT_EQ(alone.arbiter.proposals.back().handler, "lane_obstacle");
  EXPECT_EQ(alone.arbiter.hold_owner, "lane_obstacle");
  EXPECT_STREQ(alone.arbiter.narrative.reason, "Obstacle in the lane outside a bypass stretch");
  EXPECT_EQ(alone.outcome.state, TaskState::Hold);

  FakeRun tie({"a"});
  tie.now_ns += 100'000'000;
  FakeEvidence waiting;
  waiting.hold = HoldDirective::Wait;
  const auto both = tie.runner.tick(tie.now_ns, std::nullopt, 1.0, waiting,
    MeasuredMotion{tie.now_ns, 0.1}, 0.05, nullptr, standing);
  EXPECT_EQ(both.arbiter.hold_owner, "a");
}
}  // namespace
}  // namespace uamc
