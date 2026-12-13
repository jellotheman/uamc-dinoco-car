#include "sweep_runner.hpp"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <deque>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "serial_transport.hpp"
#include "sweep_recorder.hpp"
#include "sweep_safety.hpp"

namespace uamc::actuator_sweep
{
namespace
{

using physical_adapter::SerialTransport;
using physical_adapter::SerialTransportConfig;
using physical_adapter::SteadyClock;
using namespace std::chrono_literals;

constexpr auto kSendPeriod = 50ms;       // 20 Hz, twice the 10 Hz the 300 ms watchdog needs
constexpr auto kCommandBudget = 100ms;   // a command not written in this long is dropped
constexpr auto kTickWait = 10ms;
constexpr auto kFlushPeriod = 100ms;
constexpr int kNeutralRepeats = 4;
/// The car counts as at rest when the encoder has read no more than this for the hold time.
constexpr double kStandstillMps = 0.02;
constexpr auto kStandstillHold = 500ms;

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    SteadyClock::now().time_since_epoch()).count();
}

int64_t to_ns(SteadyClock::time_point t)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}

std::string trim(const std::string & text)
{
  const char * blank = " \t\r\n";
  const size_t begin = text.find_first_not_of(blank);
  if (begin == std::string::npos) {
    return "";
  }
  return text.substr(begin, text.find_last_not_of(blank) - begin + 1);
}

// Lines from a file descriptor without blocking beyond a poll timeout. End of input is sticky.
class LineReader
{
public:
  explicit LineReader(int fd) : fd_(fd), eof_(fd < 0) {}

  /// Waits up to `wait` for input and buffers what arrived.
  void pump(std::chrono::milliseconds wait)
  {
    if (eof_) {
      std::this_thread::sleep_for(wait);
      return;
    }
    struct pollfd pfd {fd_, POLLIN, 0};
    const int rc = ::poll(&pfd, 1, static_cast<int>(wait.count()));
    if (rc > 0 && (pfd.revents & (POLLIN | POLLHUP | POLLERR)) != 0) {
      char chunk[256];
      const ssize_t n = ::read(fd_, chunk, sizeof(chunk));
      if (n > 0) {
        buffer_.append(chunk, static_cast<size_t>(n));
      } else if (n == 0 || (errno != EINTR && errno != EAGAIN)) {
        eof_ = true;
      }
    } else if (rc < 0 && errno != EINTR) {
      eof_ = true;
    }
  }

  std::optional<std::string> next_line()
  {
    const size_t newline = buffer_.find('\n');
    if (newline == std::string::npos) {
      return std::nullopt;
    }
    std::string line = buffer_.substr(0, newline);
    buffer_.erase(0, newline + 1);
    return line;
  }

  /// True once the input has ended (an unterminated last line counts as input, not as an end).
  bool at_eof() const {return eof_ && buffer_.find('\n') == std::string::npos;}

private:
  int fd_;
  std::string buffer_;
  bool eof_;
};

struct Sample
{
  enum class Kind { Imu, Wheel } kind;
  int64_t t_ns;
  int64_t rx_ns;
  std::array<double, 3> gyro_base;
  double speed;
};

// Receives the port's lines on the transport's worker thread and turns them into samples with
// the same decoder, clock mapping, gyro bias and scale the sensor bridge applies.
class TelemetrySink : public physical_adapter::LineSink
{
public:
  explicit TelemetrySink(const SweepProfile & profile)
  : profile_(profile), core_(profile.bridge) {}

  void on_link_up(SteadyClock::time_point now) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    core_.on_link_up(to_ns(now));
  }

  void on_line(std::string_view line, SteadyClock::time_point receipt) override
  {
    std::string text(line);
    if (text.rfind("READY,", 0) == 0 || text.rfind("FAULT,", 0) == 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (banner_.empty()) {
        banner_ = text;
      }
    }
    text.push_back('\n');
    const int64_t rx = to_ns(receipt);
    std::lock_guard<std::mutex> lock(mutex_);
    const sensor_bridge::BridgeOutput out = core_.feed(text, rx);
    for (const auto & imu : out.imu) {
      samples_.push_back(
        {Sample::Kind::Imu, imu.stamp_steady_ns, rx, rotate_rpy(profile_.imu_rpy, imu.gyro_rad_s), 0.0});
    }
    for (const auto & twist : out.twist) {
      samples_.push_back({Sample::Kind::Wheel, twist.stamp_steady_ns, rx, {}, twist.linear_x_mps});
    }
  }

  void on_link_down(const std::string &) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    core_.on_link_down();
  }

  std::vector<Sample> drain()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<Sample> out;
    out.swap(samples_);
    return out;
  }

  sensor_bridge::BridgeSnapshot snapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return core_.snapshot();
  }

  std::string banner()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return banner_;
  }

private:
  const SweepProfile & profile_;
  std::mutex mutex_;
  sensor_bridge::SensorBridgeCore core_;
  std::vector<Sample> samples_;
  std::string banner_;
};

enum class Stop { None, Operator, Safety, Link };

/// What tick() does with a line or the end of standard input.
enum class OnInput
{
  StopTheRun,   // during motion: any input (or the end of input) ends the run at once
  LeaveInQueue  // at the arming neutral and at a pause: the caller reads the line itself
};

std::string utc_now()
{
  const std::time_t now = std::time(nullptr);
  char text[32];
  std::strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%SZ", std::gmtime(&now));
  return text;
}

class Session
{
public:
  Session(
    const SweepConfig & config, const std::vector<PlanItem> & plan, const SweepProfile & profile,
    const RunOptions & options, RunIo & io)
  : config_(config), plan_(plan), profile_(profile), options_(options), io_(io),
    sink_(profile), reader_(io.stdin_fd),
    monitor_(SafetyLimits{
        static_cast<int64_t>(config.stall_ms * 1e6), config.max_speed_mps,
        static_cast<int64_t>(config.max_motion_s * 1e9)})
  {
  }

  RunResult run();
  /// For an exception that escaped run(): neutral first, then the record, then the port. Never
  /// throws, whatever state the session was in.
  RunResult abort_on_exception(const std::string & what) noexcept;

private:
  std::ostream & out() {return *io_.out;}
  std::ostream & err() {return *io_.err;}
  int stop_signal() const {return io_.stop_requested ? io_.stop_requested() : 0;}

  bool open_link();
  void write_header();
  void print_summary();
  Stop tick(const PlanItem & item, OnInput on_input);
  Stop pause_before(const PlanItem & neutral, const PlanItem & next, int step_number, int step_total);
  bool at_standstill(int64_t now) const;
  void report_step_distance(int step_number, double to_rest_m, bool has_rest);
  void process_samples();
  bool gate_ok(int64_t now);
  RunResult finish(Stop cause, const std::string & reason, int exit_code);
  void send_neutral_burst();

  const SweepConfig & config_;
  const std::vector<PlanItem> & plan_;
  const SweepProfile & profile_;
  const RunOptions & options_;
  RunIo & io_;

  std::unique_ptr<Recorder> recorder_;
  TelemetrySink sink_;
  std::unique_ptr<SerialTransport> transport_;
  LineReader reader_;
  SafetyMonitor monitor_;

  // Encoder odometry (m, signed, from the wheel samples) and the last time the car was moving.
  double odometer_m_{0.0};
  int64_t previous_wheel_t_ns_{0};
  int64_t last_moving_ns_{0};
  double step_start_odometer_m_{0.0};
  double step_during_m_{0.0};
  int finished_step_{0};   // step number whose distance to rest is reported at the next pause

  int64_t last_send_ns_{0};
  int64_t last_flush_ns_{0};
  bool moved_{false};
  bool header_written_{false};
  bool confirmed_{false};
  std::string stop_reason_;
};

bool Session::open_link()
{
  SerialTransportConfig tc;
  tc.device = options_.device;
  tc.baud = options_.baud;
  tc.handshake_timeout = options_.handshake_timeout;
  tc.write_timeout = 50ms;
  tc.neutral_steering = 0.0;
  tc.neutral_throttle = 0.0;
  transport_ = std::make_unique<SerialTransport>(tc, nullptr, nullptr, &sink_);

  const auto give_up = SteadyClock::now() + options_.handshake_timeout + 2s;
  while (true) {
    const auto status = transport_->status();
    if (status.ready) {
      return true;
    }
    if (status.failed || status.closed) {
      stop_reason_ = status.error;
      return false;
    }
    if (stop_signal() != 0) {
      stop_reason_ = "stopped by signal while connecting";
      return false;
    }
    if (SteadyClock::now() > give_up) {
      stop_reason_ = "the ESP32 did not become ready";
      return false;
    }
    std::this_thread::sleep_for(5ms);
  }
}

void Session::write_header()
{
  std::ostringstream body;
  body << "\"schema\":\"uamc-actuator-sweep/1\",\"mode\":" << json_string(mode_name(config_.mode))
       << ",\"started_utc\":" << json_string(utc_now())
       << ",\"profile_revision\":" << json_string(profile_.revision)
       << ",\"profile_path\":" << json_string(options_.profile_path)
       << ",\"device\":" << json_string(options_.device)
       << ",\"firmware_banner\":" << json_string(sink_.banner())
       << ",\"wheelbase_m\":" << json_number(profile_.wheelbase_m)
       << ",\"max_steering_rad\":" << json_number(profile_.max_steering_rad)
       << ",\"wheel_forward_sign\":" << profile_.bridge.wheel_forward_sign
       << ",\"gyro_scale\":[" << json_number(profile_.bridge.gyro_scale[0]) << ","
       << json_number(profile_.bridge.gyro_scale[1]) << ","
       << json_number(profile_.bridge.gyro_scale[2]) << "]"
       << ",\"gyro_bias_enabled\":" << (profile_.bridge.gyro_bias_enabled ? "true" : "false")
       << ",\"imu_rpy\":[" << json_number(profile_.imu_rpy[0]) << ","
       << json_number(profile_.imu_rpy[1]) << "," << json_number(profile_.imu_rpy[2]) << "]"
       << ",\"paced\":" << (config_.paced ? "true" : "false")
       << ",\"note\":" << json_string(options_.note)
       << ",\"limits\":{\"throttle_ceiling\":" << json_number(kThrottleCeiling)
       << ",\"steer_ceiling\":" << json_number(kSteerCeiling)
       << ",\"stall_ms\":" << json_number(config_.stall_ms)
       << ",\"max_speed_mps\":" << json_number(config_.max_speed_mps)
       << ",\"max_motion_s\":" << json_number(config_.max_motion_s)
       << ",\"arming_neutral_s\":" << json_number(config_.arming_neutral_s) << "}"
       << ",\"argv\":[";
  for (size_t i = 0; i < options_.argv.size(); ++i) {
    body << (i ? "," : "") << json_string(options_.argv[i]);
  }
  body << "],\"plan\":[";
  for (size_t i = 0; i < plan_.size(); ++i) {
    const PlanItem & item = plan_[i];
    body << (i ? "," : "") << "{\"phase\":\"" << phase_name(item.phase) << "\",\"step\":"
         << item.step << ",\"steer\":" << json_number(item.steer) << ",\"throttle\":"
         << json_number(item.throttle) << ",\"duration_s\":" << json_number(item.duration_s)
         << ",\"label\":" << json_string(item.label) << "}";
  }
  body << "]";
  recorder_->header(body.str());
  header_written_ = true;
}

void Session::print_summary()
{
  int steps = 0;
  double max_throttle = 0.0;
  double min_throttle = 0.0;
  for (const PlanItem & item : plan_) {
    steps += item.phase == Phase::Step ? 1 : 0;
    max_throttle = std::max(max_throttle, item.throttle);
    min_throttle = std::min(min_throttle, item.throttle);
  }
  out() << "\nactuator_sweep " << mode_name(config_.mode) << ": " << steps << " steps, "
        << static_cast<int>(motion_duration_s(plan_)) << " s of motion after "
        << config_.arming_neutral_s << " s of neutral\n"
        << "  port      " << options_.device << " (drive firmware: "
        << sink_.banner() << ")\n"
        << "  profile   " << profile_.revision << "\n"
        << "  recording " << options_.out_path << "\n"
        << "  limits    throttle at most " << max_throttle << " (hard ceiling " << kThrottleCeiling
        << (config_.mode == Mode::Reverse ? ", reverse allowed down to " : ", never below ")
        << (config_.mode == Mode::Reverse ? min_throttle : 0.0)
        << (config_.mode == Mode::Reverse ? " in this wheels-lifted mode only" : "")
        << "), steering within +/-1, speed cap " << config_.max_speed_mps
        << " m/s, telemetry stall " << config_.stall_ms << " ms, motion time cap "
        << config_.max_motion_s << " s\n"
        << "  stops     during motion ANY input, Ctrl-C, SIGTERM or end of input send neutral and exit at "
           "once; so do a telemetry stall, the speed cap and the time cap.\n"
        << "            The firmware watchdog (300 ms) is the backstop if this program dies.\n"
        << "  The car must be restrained as the mode requires, the cutoff within reach, and "
           "someone beside it.\n";
  if (config_.mode != Mode::Bench && config_.mode != Mode::Reverse) {
    out() << "  Throttle steps move the car on the ground: clear the floor ahead.\n";
  }
  if (config_.paced) {
    out() << "  paced     after each step the car goes to neutral and waits for you: reposition it, then\n"
             "            type n + Enter to run the next step, or q + Enter to end the run.\n";
  }
  out() << "\nType go and press Enter to start moving the car, or anything else to cancel: "
        << std::flush;
}

void Session::process_samples()
{
  for (const Sample & sample : sink_.drain()) {
    if (sample.kind == Sample::Kind::Imu) {
      monitor_.on_imu(sample.rx_ns);
      recorder_->imu(sample.t_ns, sample.rx_ns, sample.gyro_base);
    } else {
      monitor_.on_wheel(sample.rx_ns, sample.speed);
      const int64_t dt_ns = sample.t_ns - previous_wheel_t_ns_;
      if (previous_wheel_t_ns_ != 0 && dt_ns > 0 && dt_ns < 200'000'000 && std::isfinite(sample.speed)) {
        odometer_m_ += sample.speed * static_cast<double>(dt_ns) / 1e9;
      }
      previous_wheel_t_ns_ = sample.t_ns;
      if (!(std::fabs(sample.speed) <= kStandstillMps)) {
        last_moving_ns_ = sample.rx_ns;
      }
      recorder_->wheel(sample.t_ns, sample.rx_ns, sample.speed);
    }
  }
}

bool Session::at_standstill(int64_t now) const
{
  return monitor_.streams_fresh(now) && now - last_moving_ns_ >= kStandstillHold.count() * 1'000'000;
}

void Session::report_step_distance(int step_number, double to_rest_m, bool has_rest)
{
  char text[160];
  if (has_rest) {
    std::snprintf(
      text, sizeof(text), "\"step\":%d,\"during_m\":%.3f,\"to_rest_m\":%.3f", step_number - 1,
      step_during_m_, to_rest_m);
    out() << "    step " << step_number << " travelled " << std::fixed << std::setprecision(2)
          << step_during_m_ << " m during the step, " << to_rest_m << " m until it stopped"
          << " (encoder)\n" << std::defaultfloat << std::flush;
  } else {
    std::snprintf(text, sizeof(text), "\"step\":%d,\"during_m\":%.3f", step_number - 1, step_during_m_);
    out() << "    step " << step_number << " travelled " << std::fixed << std::setprecision(2)
          << step_during_m_ << " m (encoder)\n" << std::defaultfloat << std::flush;
  }
  recorder_->event(steady_ns(), "step_distance", text);
}

bool Session::gate_ok(int64_t now)
{
  if (!monitor_.streams_fresh(now)) {
    return false;
  }
  const auto snapshot = sink_.snapshot();
  if (!snapshot.mapper_ready || snapshot.refused) {
    return false;
  }
  return !profile_.bridge.gyro_bias_enabled || snapshot.gyro_bias.learned;
}

// One pass of the control loop: wait up to 10 ms for input, then handle samples, stop requests,
// the safety rules and the 20 Hz command resend for `item`.
Stop Session::tick(const PlanItem & item, OnInput on_input)
{
  const int64_t before = steady_ns();
  const int64_t until_send = last_send_ns_ + std::chrono::duration_cast<std::chrono::nanoseconds>(kSendPeriod).count() - before;
  const auto wait = std::chrono::milliseconds(
    std::clamp<int64_t>(until_send / 1'000'000, 0, kTickWait.count()));
  reader_.pump(wait);
  const int64_t now = steady_ns();

  process_samples();

  if (const int signal_number = stop_signal(); signal_number != 0) {
    stop_reason_ = "stopped by signal " + std::to_string(signal_number);
    return Stop::Operator;
  }
  if (on_input == OnInput::StopTheRun) {
    if (auto line = reader_.next_line()) {
      stop_reason_ = "operator pressed Enter";
      return Stop::Operator;
    }
    if (reader_.at_eof()) {
      stop_reason_ = "end of input";
      return Stop::Operator;
    }
  }
  if (const auto abort = monitor_.check(now)) {
    stop_reason_ = abort->reason;
    return Stop::Safety;
  }
  const auto status = transport_->status();
  if (!status.ready) {
    stop_reason_ = "serial link lost: " + status.error;
    return Stop::Link;
  }
  if (now - last_send_ns_ >= std::chrono::duration_cast<std::chrono::nanoseconds>(kSendPeriod).count()) {
    // The last guard before the wire: a plan is checked up front, and each command again here.
    if (!throttle_allowed(config_.mode, item.throttle) ||
      !(std::fabs(item.steer) <= kSteerCeiling))
    {
      stop_reason_ = "command outside the hard limits refused";
      return Stop::Safety;
    }
    const bool sent = transport_->submit(item.steer, item.throttle, SteadyClock::now() + kCommandBudget);
    recorder_->command(now, phase_name(item.phase), item.step, item.steer, item.throttle, sent);
    last_send_ns_ = now;
    if (!sent) {
      stop_reason_ = "the serial link refused the command";
      return Stop::Link;
    }
    if (item.throttle != 0.0) {
      moved_ = true;
    }
  }
  if (now - last_flush_ns_ >= std::chrono::duration_cast<std::chrono::nanoseconds>(kFlushPeriod).count()) {
    recorder_->flush();
    last_flush_ns_ = now;
  }
  return Stop::None;
}

// Operator pause at neutral before `next`: neutral is resent at the usual rate and every safety
// check of tick() applies. The prompt appears only once the encoder shows the car at rest; n is
// accepted only after that, and only while the car is at rest again.
Stop Session::pause_before(
  const PlanItem & neutral, const PlanItem & next, int step_number, int step_total)
{
  PlanItem pause = neutral;
  pause.phase = Phase::Pause;
  const int64_t pause_start = steady_ns();
  const int64_t minimum_ns = static_cast<int64_t>(neutral.duration_s * 1e9);
  const int64_t timeout_ns = static_cast<int64_t>(config_.standstill_timeout_s * 1e9);
  const int64_t answer_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(options_.confirm_timeout).count();
  recorder_->event(pause_start, "pause_start", "\"step\":" + std::to_string(next.step));
  if (step_number > 1) {
    out() << "  Neutral sent; waiting for the car to stand still...\n" << std::flush;
  } else {
    out() << "\nNeutral sent; waiting for the car to stand still...\n" << std::flush;
  }
  bool prompted = false;
  while (true) {
    const Stop stop = tick(pause, OnInput::LeaveInQueue);
    if (stop != Stop::None) {
      return stop;
    }
    const int64_t now = steady_ns();
    bool run_next = false;
    while (auto line = reader_.next_line()) {
      const std::string answer = trim(*line);
      if (answer == "q") {
        stop_reason_ = "operator ended the run at the pause";
        return Stop::Operator;
      }
      if (!prompted) {
        out() << "Ignored '" << answer << "': wait for the prompt (the car has not come to rest yet).\n"
              << std::flush;
      } else if (answer == "n") {
        if (at_standstill(now)) {
          run_next = true;
          break;
        }
        out() << "The car is still moving: let go of it, wait a moment and type n again.\n" << std::flush;
      } else {
        out() << "Type n + Enter to run the next step, or q + Enter to end the run.\n" << std::flush;
      }
    }
    if (run_next) {
      recorder_->event(now, "pause_end", "\"step\":" + std::to_string(next.step));
      return Stop::None;
    }
    if (reader_.at_eof()) {
      stop_reason_ = "end of input at the pause";
      return Stop::Operator;
    }
    if (!prompted) {
      if (now - pause_start >= minimum_ns && at_standstill(now)) {
        prompted = true;
        if (finished_step_ > 0) {
          report_step_distance(finished_step_, odometer_m_ - step_start_odometer_m_, true);
          finished_step_ = 0;
        }
        char text[200];
        std::snprintf(
          text, sizeof(text), "Next: step %d/%d: throttle %.3f, steer %.3f, for %.1f s.", step_number,
          step_total, next.throttle, next.steer, next.duration_s);
        out() << text << "\n  Reposition the car if needed. Type n + Enter to run it, q + Enter to end the run.\n"
              << std::flush;
      } else if (now - pause_start > timeout_ns) {
        stop_reason_ = "the car did not come to rest within " +
          std::to_string(static_cast<int>(config_.standstill_timeout_s)) +
          " s of neutral (the encoder still reports motion)";
        return Stop::Safety;
      }
    } else if (now - pause_start > answer_ns) {
      stop_reason_ = "no answer at the pause in time";
      return Stop::Operator;
    }
  }
}

void Session::send_neutral_burst()
{
  // Neutral over and over for a moment: one lost frame must not be the last word.
  for (int i = 0; i < kNeutralRepeats; ++i) {
    if (!transport_->status().ready) {
      return;
    }
    transport_->submit_neutral(SteadyClock::now() + 200ms);
    std::this_thread::sleep_for(40ms);
  }
}

RunResult Session::finish(Stop cause, const std::string & reason, int exit_code)
{
  const bool link_ok = transport_ && transport_->status().ready;
  if (transport_) {
    send_neutral_burst();
    process_samples();
  }
  const int64_t now = steady_ns();
  if (recorder_ && header_written_) {
    recorder_->event(now, "neutral_sent", std::string("\"link_ok\":") + (link_ok ? "true" : "false"));
    recorder_->end(now, exit_code == kExitCompleted ? "completed" : "aborted", reason);
  }
  if (transport_) {
    transport_->close();  // sends neutral once more, then closes the port
  }
  if (recorder_ && !header_written_) {
    // Nothing was recorded: do not leave an empty file behind.
    const std::string path = recorder_->path();
    recorder_.reset();
    std::remove(path.c_str());
  }
  recorder_.reset();

  if (exit_code == kExitCompleted) {
    out() << "\nSweep complete: neutral sent, port closed. Recording: " << options_.out_path << "\n";
  } else if (cause == Stop::Operator) {
    out() << "\nStopped: " << reason << ". Neutral sent, port closed.\n";
  } else if (!link_ok && cause == Stop::Link) {
    err() << "\nABORT: " << reason << ". The serial link is gone, so neutral could not be sent; "
          << "the firmware watchdog returns the car to neutral within 300 ms. Use the cutoff if "
             "it keeps moving.\n";
  } else {
    err() << "\nABORT: " << reason << ". Neutral sent, port closed.\n";
  }
  return RunResult{exit_code, reason, moved_};
}

RunResult Session::abort_on_exception(const std::string & what) noexcept
{
  const std::string reason = "unexpected error: " + what;
  // Each step guarded on its own: a failure of one (a closed output stream, a full disk) must not
  // keep the car from neutral or the port from closing.
  try {
    if (transport_) {
      send_neutral_burst();   // goes out only if the link can still take a whole frame
    }
  } catch (...) {
  }
  try {
    if (recorder_ && header_written_) {
      recorder_->end(steady_ns(), "aborted", reason);
    }
  } catch (...) {
  }
  try {
    if (transport_) {
      transport_->close();   // sends neutral once more, then closes the port
    }
  } catch (...) {
  }
  try {
    err() << "\nABORT: " << reason << ". Neutral sent where the link allowed, port closed.\n";
  } catch (...) {
  }
  return RunResult{kExitAborted, reason, moved_};
}

RunResult Session::run()
{
  try {
    validate_plan(plan_, throttle_floor(config_.mode));
    recorder_ = std::make_unique<Recorder>(options_.out_path);
  } catch (const std::exception & error) {
    err() << "actuator_sweep: " << error.what() << "\n";
    return RunResult{kExitUsage, error.what(), false};
  }

  if (!open_link()) {
    std::string why = stop_reason_;
    if (why.find("TIOCEXCL") != std::string::npos || why.find("busy") != std::string::npos || why.find("locked") != std::string::npos ||
      why.find("Device or resource busy") != std::string::npos)
    {
      why += " (the port is held by another program: stop vehicle_link, sensor_bridge or any serial monitor)";
    }
    err() << "actuator_sweep: cannot use the ESP32 port " << options_.device << ": " << why << "\n";
    return finish(Stop::Link, why, kExitNotStarted);
  }
  const int64_t ready_ns = steady_ns();
  write_header();
  recorder_->event(ready_ns, "link_ready");
  print_summary();

  // Neutral while the operator reads and types: this also is the ESC's arming time.
  const PlanItem & arming = plan_.front();
  const int64_t confirm_deadline = ready_ns +
    std::chrono::duration_cast<std::chrono::nanoseconds>(options_.confirm_timeout).count();
  const int64_t arming_ns = static_cast<int64_t>(arming.duration_s * 1e9);
  const int64_t ready_limit_ns = static_cast<int64_t>(config_.ready_timeout_s * 1e9);
  bool announced_wait = false;
  while (true) {
    const Stop stop = tick(arming, OnInput::LeaveInQueue);
    const int64_t now = steady_ns();
    if (stop != Stop::None) {
      return finish(stop, stop_reason_, stop == Stop::Operator ? kExitOperatorStop : kExitAborted);
    }
    if (!confirmed_) {
      if (auto line = reader_.next_line()) {
        if (trim(*line) == "go") {
          confirmed_ = true;
          recorder_->event(now, "go_confirmed");
        } else {
          return finish(Stop::Operator, "not confirmed (typed '" + trim(*line) + "')", kExitOperatorStop);
        }
      } else if (reader_.at_eof()) {
        return finish(Stop::Operator, "end of input before the confirmation", kExitOperatorStop);
      }
      if (now > confirm_deadline) {
        return finish(Stop::Operator, "no confirmation typed in time", kExitOperatorStop);
      }
    }
    // Telemetry must be live before the car may move, whether or not it was confirmed yet.
    if (!gate_ok(now) && now - ready_ns > ready_limit_ns) {
      return finish(
        Stop::Link,
        "telemetry not ready after " + std::to_string(static_cast<int>(config_.ready_timeout_s)) +
        " s (IMU and wheel samples, clock mapping and the gyro bias must all be there; keep the car still)",
        kExitNotStarted);
    }
    if (confirmed_ && now - ready_ns >= arming_ns && gate_ok(now)) {
      break;
    }
    if (confirmed_ && !announced_wait && now - ready_ns >= arming_ns) {
      out() << "Waiting for the gyro bias and telemetry before moving (keep the car still)...\n";
      announced_wait = true;
    }
  }

  const int64_t motion_start = steady_ns();
  recorder_->event(motion_start, "motion_start");
  last_moving_ns_ = std::max(last_moving_ns_, ready_ns);
  int step_total = 0;
  for (const PlanItem & item : plan_) {
    step_total += item.phase == Phase::Step ? 1 : 0;
  }
  if (config_.paced) {
    out() << "Paced run: " << step_total << " steps. During a step ANY input stops the car.\n" << std::flush;
  } else {
    monitor_.begin_motion(motion_start);
    out() << "Moving. Press Enter to stop.\n" << std::flush;
  }
  for (size_t i = 1; i < plan_.size(); ++i) {
    const PlanItem & item = plan_[i];
    if (config_.paced && item.phase == Phase::Neutral && i + 1 < plan_.size() &&
      plan_[i + 1].phase == Phase::Step)
    {
      const Stop stop = pause_before(item, plan_[i + 1], plan_[i + 1].step + 1, step_total);
      if (stop != Stop::None) {
        return finish(stop, stop_reason_, stop == Stop::Operator ? kExitOperatorStop : kExitAborted);
      }
      continue;   // the pause replaced the fixed neutral gap
    }
    const int64_t item_start = steady_ns();
    recorder_->event(item_start, "item_start", "\"index\":" + std::to_string(i));
    if (item.phase == Phase::Step) {
      step_start_odometer_m_ = odometer_m_;
      if (config_.paced) {
        monitor_.begin_motion(item_start);
      }
    }
    out() << "  [" << i << "/" << plan_.size() - 1 << "] " << item.label << ": steer " << item.steer
          << ", throttle " << item.throttle << ", " << item.duration_s << " s\n" << std::flush;
    const int64_t item_end = item_start + static_cast<int64_t>(item.duration_s * 1e9);
    while (steady_ns() < item_end) {
      const Stop stop = tick(item, OnInput::StopTheRun);
      if (stop != Stop::None) {
        return finish(stop, stop_reason_, stop == Stop::Operator ? kExitOperatorStop : kExitAborted);
      }
    }
    if (item.phase == Phase::Step) {
      if (config_.paced) {
        monitor_.end_motion(steady_ns());
      }
      step_during_m_ = odometer_m_ - step_start_odometer_m_;
      const bool pause_follows = config_.paced && i + 2 < plan_.size() &&
        plan_[i + 1].phase == Phase::Neutral && plan_[i + 2].phase == Phase::Step;
      if (pause_follows) {
        finished_step_ = item.step + 1;   // reported with the distance to rest at the pause
      } else {
        report_step_distance(item.step + 1, 0.0, false);
      }
    }
  }
  return finish(Stop::None, "plan completed", kExitCompleted);
}

}  // namespace

RunResult run_sweep(
  const SweepConfig & config, const std::vector<PlanItem> & plan, const SweepProfile & profile,
  const RunOptions & options, RunIo & io)
{
  Session session(config, plan, profile, options, io);
  // An exception must never reach std::terminate with the port open: the firmware watchdog would
  // be the only thing left to stop the car.
  try {
    return session.run();
  } catch (const std::exception & error) {
    return session.abort_on_exception(error.what());
  } catch (...) {
    return session.abort_on_exception("unknown exception");
  }
}

}  // namespace uamc::actuator_sweep
