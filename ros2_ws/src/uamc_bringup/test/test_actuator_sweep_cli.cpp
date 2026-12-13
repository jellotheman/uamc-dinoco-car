// The real actuator_sweep executable as a child process: usage errors, real signals and the real
// stdin wiring, against the fake car on a PTY. The in-process runner tests are in
// test_actuator_sweep.cpp; this file checks the program around them.
#include <gtest/gtest.h>

#include <fcntl.h>
#include <signal.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "fake_car.hpp"
#include "sweep_plan.hpp"
#include "test_temp_dir.hpp"

using namespace std::chrono_literals;
using uamc::test::FakeCar;
using uamc::test::steady_ns;

namespace
{

constexpr int64_t kMs = 1'000'000;

struct ChildResult
{
  int exit_code{-1};
  int term_signal{0};
};

class Child
{
public:
  Child(const std::vector<std::string> & args, const std::string & stdout_path, const std::string & stderr_path)
  {
    int pipe_fds[2];
    EXPECT_EQ(::pipe(pipe_fds), 0);
    stdin_fd_ = pipe_fds[1];
    pid_ = ::fork();
    if (pid_ == 0) {
      ::dup2(pipe_fds[0], 0);
      ::close(pipe_fds[0]);
      ::close(pipe_fds[1]);
      const int out = ::open(stdout_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
      const int err = ::open(stderr_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
      ::dup2(out, 1);
      ::dup2(err, 2);
      std::vector<char *> argv;
      static const std::string program = ACTUATOR_SWEEP_PATH;
      argv.push_back(const_cast<char *>(program.c_str()));
      for (const auto & a : args) {
        argv.push_back(const_cast<char *>(a.c_str()));
      }
      argv.push_back(nullptr);
      ::execv(program.c_str(), argv.data());
      ::_exit(127);
    }
    ::close(pipe_fds[0]);
  }

  ~Child()
  {
    if (pid_ > 0) {
      ::kill(pid_, SIGKILL);
      ::waitpid(pid_, nullptr, 0);
    }
    if (stdin_fd_ >= 0) {
      ::close(stdin_fd_);
    }
  }

  void type(const std::string & text)
  {
    ASSERT_EQ(::write(stdin_fd_, text.data(), text.size()), static_cast<ssize_t>(text.size()));
  }

  void close_stdin()
  {
    ::close(stdin_fd_);
    stdin_fd_ = -1;
  }

  void signal(int number) {::kill(pid_, number);}

  ChildResult wait(std::chrono::milliseconds timeout = 20000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    int status = 0;
    while (std::chrono::steady_clock::now() < deadline) {
      const pid_t done = ::waitpid(pid_, &status, WNOHANG);
      if (done == pid_) {
        pid_ = -1;
        ChildResult result;
        if (WIFEXITED(status)) {
          result.exit_code = WEXITSTATUS(status);
        } else if (WIFSIGNALED(status)) {
          result.term_signal = WTERMSIG(status);
        }
        return result;
      }
      std::this_thread::sleep_for(5ms);
    }
    ADD_FAILURE() << "the child did not exit in time";
    return {};
  }

private:
  pid_t pid_{-1};
  int stdin_fd_{-1};
};

std::string read_file(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

class SweepCli : public ::testing::Test
{
protected:
  void TearDown() override
  {
    car_.stop();
  }

  std::string file(const std::string & name) const {return dir_.file(name);}

  // The quick two-step throttle run against the fake car, as the user would type it.
  std::vector<std::string> run_args() const
  {
    return {"throttle", "--profile", ACTUATOR_SWEEP_PROFILE_PATH, "--device", car_.path(),
            "--out", file("run.jsonl"), "--note", "test run, fake car", "--start", "0.25",
            "--stop", "0.30", "--step", "0.05", "--hold-s", "1", "--gap-s", "1",
            "--handshake-timeout-s", "3", "--fixed-schedule"};
  }

  // The same run, operator-paced (the default of the real tool).
  std::vector<std::string> paced_args() const
  {
    auto args = run_args();
    args.pop_back();
    return args;
  }

  // Waits until `needle` has appeared `times` times in the program's output.
  bool wait_for_output(const std::string & needle, size_t times, std::chrono::milliseconds timeout = 25000ms)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      const std::string text = read_file(file("out"));
      size_t n = 0;
      for (size_t at = text.find(needle); at != std::string::npos; at = text.find(needle, at + 1)) {
        ++n;
      }
      if (n >= times) {
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }

  // Types go, waits for the first throttle frame on the wire, and returns.
  void start_and_wait_for_motion(Child & child)
  {
    car_.start();
    child.type("go\n");
    ASSERT_TRUE(car_.wait_for_motion(15000ms)) << read_file(file("err")) << read_file(file("out"));
  }

  // Removed with the fixture on every way out, under $TMPDIR or the test's working directory.
  uamc::test::TempDir dir_{"uamc-sweep-cli"};
  FakeCar car_;
};

TEST_F(SweepCli, HelpPrintsTheUsageAndExitsZero)
{
  Child child({"--help"}, file("out"), file("err"));
  EXPECT_EQ(child.wait().exit_code, 0);
  EXPECT_NE(read_file(file("out")).find("Exit codes"), std::string::npos);
  const std::string help = read_file(file("out"));
  EXPECT_NE(help.find("reverse"), std::string::npos);
  EXPECT_NE(help.find("--reverse-max"), std::string::npos);
}

TEST_F(SweepCli, UsageErrorsExitTwoWithoutOpeningAnything)
{
  const std::string note = "tile floor, full battery";
  const std::vector<std::vector<std::string>> bad = {
    {},
    {"drive"},
    {"throttle"},
    {"throttle", "--note", note, "--stop", "0.5"},
    {"throttle", "--note", note, "--start", "-0.1"},
    {"throttle", "--note", note, "--start", "0"},
    {"throttle", "--note", note, "--stall-ms", "300"},
    {"throttle", "--note", note, "--arming-s", "2"},
    {"throttle", "--note", note, "--max-speed", "2"},
    {"throttle", "--note", note, "--max-motion-s", "500"},
    {"steer", "--note", note, "--steer-limit", "1.5"},
    {"steer", "--note", note, "--steer-throttle", "0.6"},
    {"bench", "--bench-throttle-max", "0.5"},
    {"reverse", "--reverse-max", "0.6"},
    {"reverse", "--reverse-max", "0"},
    {"reverse", "--fixed-schedule"},
    {"reverse", "--bench-steer", "0.3"},
    {"bench", "--reverse-max", "0.3"},
    {"throttle", "--note", note, "--reverse-max", "0.3"},
    {"throttle", "--note", note, "--profile", "/nonexistent/profile.yaml"},
  };
  for (const auto & args : bad) {
    Child child(args, file("out"), file("err"));
    EXPECT_EQ(child.wait().exit_code, 2) << "args: " << (args.empty() ? "" : args[0]) << " " << read_file(file("err"));
    EXPECT_FALSE(read_file(file("err")).empty());
  }
  // None of them created a recording.
  EXPECT_NE(::access(file("run.jsonl").c_str(), F_OK), 0);
}

class SweepCliSignal : public SweepCli, public ::testing::WithParamInterface<int> {};

TEST_P(SweepCliSignal, ASignalDuringMotionSendsNeutralAndExits)
{
  Child child(run_args(), file("out"), file("err"));
  start_and_wait_for_motion(child);
  std::this_thread::sleep_for(150ms);
  const int64_t signalled = steady_ns();
  child.signal(GetParam());
  const ChildResult result = child.wait();
  EXPECT_EQ(result.exit_code, 3) << "signal " << GetParam() << " " << read_file(file("err"));
  EXPECT_EQ(result.term_signal, 0);
  const int64_t neutral = car_.first_neutral_after(signalled);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - signalled, 300 * kMs);
  const auto commands = car_.commands();
  EXPECT_EQ(commands.back().throttle, 0.0);
  EXPECT_NE(read_file(file("out")).find("Stopped"), std::string::npos);
  EXPECT_NE(read_file(file("run.jsonl")).find("\"status\":\"aborted\""), std::string::npos);
}

INSTANTIATE_TEST_SUITE_P(Signals, SweepCliSignal, ::testing::Values(SIGINT, SIGTERM, SIGHUP));

TEST_F(SweepCli, EnterOnStandardInputStopsTheRun)
{
  Child child(run_args(), file("out"), file("err"));
  start_and_wait_for_motion(child);
  const int64_t pressed = steady_ns();
  child.type("\n");
  EXPECT_EQ(child.wait().exit_code, 3);
  const int64_t neutral = car_.first_neutral_after(pressed);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - pressed, 300 * kMs);
}

TEST_F(SweepCli, ClosingStandardInputStopsTheRun)
{
  Child child(run_args(), file("out"), file("err"));
  start_and_wait_for_motion(child);
  const int64_t closed = steady_ns();
  child.close_stdin();
  EXPECT_EQ(child.wait().exit_code, 3);
  const int64_t neutral = car_.first_neutral_after(closed);
  ASSERT_GT(neutral, 0);
  EXPECT_LT(neutral - closed, 300 * kMs);
}

TEST_F(SweepCli, AnythingButGoCancelsBeforeMotion)
{
  Child child(run_args(), file("out"), file("err"));
  car_.start();
  child.type("yes\n");
  EXPECT_EQ(child.wait().exit_code, 3);
  EXPECT_FALSE(car_.moved());
}

TEST_F(SweepCli, ACompleteRunExitsZeroAndLeavesARecording)
{
  Child child(run_args(), file("out"), file("err"));
  car_.start();
  child.type("go\n");
  const ChildResult result = child.wait(30000ms);
  EXPECT_EQ(result.exit_code, 0) << read_file(file("err")) << read_file(file("out"));
  const std::string recording = read_file(file("run.jsonl"));
  EXPECT_NE(recording.find("\"status\":\"completed\""), std::string::npos);
  EXPECT_NE(recording.find("\"argv\":[\""), std::string::npos);  // the arguments are in the header
  EXPECT_EQ(car_.commands().back().throttle, 0.0);
  // The fitter's reader accepts what the C++ recorder wrote, and finds both steps in it.
  const std::string check = std::string("PYTHONPATH='") + BRINGUP_PACKAGE_DIR + "' python3 -I -c \"" +
    "import sys; sys.path.insert(0, '" + BRINGUP_PACKAGE_DIR + "');" +
    "from uamc_bringup import actuator_fit as f;" +
    "r = f.read_recording('" + file("run.jsonl") + "');" +
    "assert r.mode == 'throttle' and len(r.wheels) > 300 and len(r.imus) > 100, r.mode;" +
    "assert len([i for i in r.plan if i['phase'] == 'step']) == 2\"";
  EXPECT_EQ(std::system(check.c_str()), 0);
}

// The fitter refuses recordings whose commands break the caps, so its constants must be the
// sweep's: the sweep's C++ constants are the one source and this is the check on the Python copy.
std::string python_constant(const std::string & name)
{
  const std::string command = std::string("python3 -I -c \"import sys; sys.path.insert(0, '") +
    BRINGUP_PACKAGE_DIR + "'); from uamc_bringup import actuator_fit as f; print(repr(f." + name + "))\"";
  FILE * pipe = ::popen(command.c_str(), "r");
  if (pipe == nullptr) {
    return "";
  }
  char buffer[64] = {};
  const char * got = std::fgets(buffer, sizeof(buffer), pipe);
  ::pclose(pipe);
  return got == nullptr ? "" : buffer;
}

TEST(SweepCaps, ThePythonFitterUsesTheSweepsThrottleAndSteeringCeilings)
{
  const std::string throttle = python_constant("THROTTLE_CEILING");
  const std::string steer = python_constant("STEER_CEILING");
  ASSERT_FALSE(throttle.empty());
  ASSERT_FALSE(steer.empty());
  EXPECT_EQ(std::strtod(throttle.c_str(), nullptr), uamc::actuator_sweep::kThrottleCeiling) << throttle;
  EXPECT_EQ(std::strtod(steer.c_str(), nullptr), uamc::actuator_sweep::kSteerCeiling) << steer;
}

class SweepCliPaced : public SweepCli {};

TEST_F(SweepCliPaced, IsTheDefaultAndRunsToTheEndOnN)
{
  Child child(paced_args(), file("out"), file("err"));
  car_.start();
  child.type("go\n");
  ASSERT_TRUE(wait_for_output("Type n + Enter", 1)) << read_file(file("out")) << read_file(file("err"));
  std::this_thread::sleep_for(600ms);
  EXPECT_FALSE(car_.moved());
  child.type("n\n");
  ASSERT_TRUE(wait_for_output("Type n + Enter", 2));
  child.type("n\n");
  const ChildResult result = child.wait(30000ms);
  EXPECT_EQ(result.exit_code, 0) << read_file(file("err")) << read_file(file("out"));
  EXPECT_NE(read_file(file("out")).find("travelled"), std::string::npos);
  EXPECT_NE(read_file(file("run.jsonl")).find("\"event\":\"pause_start\""), std::string::npos);
  EXPECT_EQ(car_.commands().back().throttle, 0.0);
}

TEST_F(SweepCliPaced, AnyInputDuringAStepAndSignalsAtAPauseStopTheRealProgram)
{
  {
    Child child(paced_args(), file("out"), file("err"));
    car_.start();
    child.type("go\n");
    ASSERT_TRUE(wait_for_output("Type n + Enter", 1));
    child.type("n\n");
    ASSERT_TRUE(car_.wait_for_motion(5000ms));
    const int64_t pressed = steady_ns();
    child.type("\n");
    EXPECT_EQ(child.wait().exit_code, 3);
    const int64_t neutral = car_.first_neutral_after(pressed);
    ASSERT_GT(neutral, 0);
    EXPECT_LT(neutral - pressed, 300 * kMs);
  }
  for (const int number : {SIGINT, SIGTERM}) {
    FakeCar car;
    car.start();
    std::vector<std::string> args = paced_args();
    for (size_t i = 0; i + 1 < args.size(); ++i) {
      if (args[i] == "--device") {args[i + 1] = car.path();}
      if (args[i] == "--out") {args[i + 1] = file("run" + std::to_string(number) + ".jsonl");}
    }
    { std::ofstream(file("out")); }   // no stale prompt from the previous child
    Child child(args, file("out"), file("err"));
    child.type("go\n");
    ASSERT_TRUE(wait_for_output("Type n + Enter", 1));
    child.signal(number);
    const ChildResult result = child.wait();
    EXPECT_EQ(result.exit_code, 3) << number;
    EXPECT_EQ(result.term_signal, 0);
    EXPECT_FALSE(car.moved());
    EXPECT_EQ(car.commands().back().throttle, 0.0);
    car.stop();
  }
}

}  // namespace
