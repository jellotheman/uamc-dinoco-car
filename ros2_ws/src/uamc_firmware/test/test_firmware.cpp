#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "sim_platform.hpp"
#include "../dinoco_esp32/dinoco_controller.h"

namespace {

int g_failures = 0;

#define CHECK(expr)                                                          \
  do {                                                                       \
    if (!(expr)) {                                                           \
      std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << ": " #expr      \
                << "\n";                                                     \
      ++g_failures;                                                          \
    }                                                                        \
  } while (0)

std::vector<std::string> splitLines(const std::string& text) {
  std::vector<std::string> lines;
  std::istringstream iss(text);
  std::string line;
  while (std::getline(iss, line)) {
    if (!line.empty()) {
      lines.push_back(line);
    }
  }
  return lines;
}

bool containsLinePrefix(const std::vector<std::string>& lines,
                        const std::string& prefix) {
  return std::any_of(lines.begin(), lines.end(), [&](const std::string& l) {
    return l.rfind(prefix, 0) == 0;
  });
}

void runSteps(dinoco::DinocoController<sim::SimPlatform>& ctrl,
              sim::SimPlatform& plat, int count, int64_t step_us = 1000) {
  for (int i = 0; i < count; ++i) {
    ctrl.step();
    plat.drainTx();
    mock_arduino::advanceUs(step_us);
  }
}

void testBusStartupFailureAndRecovery() {
  sim::SimPlatform plat;
  plat.bus_begin_succeeds = false;
  plat.wheel_angle = 100;
  plat.setImuSamples(10, -20, 981, 5, -5, 0);

  dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
  ctrl.setup(UAMC_ENABLE_DRIVE != 0);

  CHECK(!ctrl.busState().ready());
  CHECK(ctrl.busState().state() == dinoco::BusState::State::retry_wait);
  CHECK(plat.bus_begin_attempts == 1);

  // Run 400 ms (< 500 ms retry interval): no extra Wire.begin attempt yet.
  runSteps(ctrl, plat, 400, 1000);
  CHECK(!ctrl.busState().ready());
  CHECK(plat.bus_begin_attempts == 1);

  const auto pre_recovery_lines = splitLines(plat.tx_transcript);
  CHECK(containsLinePrefix(pre_recovery_lines, "W1,0,0,E,-1,-1,0,"));
  CHECK(containsLinePrefix(pre_recovery_lines, "I1,0,0,0,0,0,0,0,0,0,"));

  // Next retry at 500 ms still fails -> backoff another 500 ms.
  runSteps(ctrl, plat, 200, 1000);
  CHECK(!ctrl.busState().ready());
  CHECK(plat.bus_begin_attempts == 2);

  // Now bus hardware recovers before the 1000 ms retry.
  plat.bus_begin_succeeds = true;
  plat.tx_transcript.clear();
  runSteps(ctrl, plat, 500, 1000);

  CHECK(ctrl.busState().ready());
  CHECK(ctrl.busState().state() == dinoco::BusState::State::ready);
  CHECK(plat.bus_begin_attempts == 3);
  CHECK(plat.bus_configured);

  // Run past the 2 s IMU power-on guard, then IMU config (4 steps + delays).
  plat.wheel_angle = 120;
  runSteps(ctrl, plat, 2300, 1000);
  plat.wheel_angle = 130;
  runSteps(ctrl, plat, 20, 1000);

  const auto post_lines = splitLines(plat.tx_transcript);
  CHECK(containsLinePrefix(post_lines, "W1,"));
  bool saw_wheel_v = false;
  bool saw_imu_valid = false;
  for (const auto& line : post_lines) {
    if (line.rfind("W1,", 0) == 0 && line.find(",V,32,") != std::string::npos) {
      saw_wheel_v = true;
    }
    if (line.rfind("I1,", 0) == 0 && line.find(",1,10,-20,981,5,-5,0,") != std::string::npos) {
      saw_imu_valid = true;
    }
  }
  CHECK(saw_wheel_v);
  CHECK(saw_imu_valid);
}

void testImuBoundedOneStepPerLoopAndRecovery() {
  sim::SimPlatform plat;
  plat.setImuSamples(100, 200, 981, 10, 20, 30);

  dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
  ctrl.setup(false);
  CHECK(ctrl.busState().ready());

  // Nothing touches the IMU before the 2 s power-on guard ends.
  mock_arduino::resetClock(dinoco::ImuSensor::kPowerOnDelayUs - 1);
  ctrl.step();
  plat.drainTx();
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::identify);
  CHECK(plat.imu_writes.empty());

  mock_arduino::resetClock(dinoco::ImuSensor::kPowerOnDelayUs);

  // Step 1: identify only.
  ctrl.step();
  plat.drainTx();
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::configure);
  CHECK(plat.imu_writes.size() == 1);

  // Step 2: configure only -> enters units with 25 ms delay.
  ctrl.step();
  plat.drainTx();
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::units);
  CHECK(plat.imu_writes.size() == 2);

  // Before 25 ms elapses, units step must wait.
  mock_arduino::advanceUs(10000);
  ctrl.step();
  plat.drainTx();
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::units);

  // After 25 ms, units step executes once.
  mock_arduino::advanceUs(20000);
  ctrl.step();
  plat.drainTx();
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::start);

  // Next step starts ACCGYRO mode and enters sample after 100 ms.
  ctrl.step();
  plat.drainTx();
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::sample);

  mock_arduino::advanceUs(110000);
  plat.tx_transcript.clear();
  ctrl.step();
  plat.drainTx();
  CHECK(plat.tx_transcript.find(",1,100,200,981,10,20,30,") != std::string::npos);

  // Inject wrong OPR_MODE (e.g., chip reset to 0x00) -> IMU must mark invalid & retry.
  plat.imu_regs[0x3D] = 0x00;
  mock_arduino::advanceUs(25000);
  plat.tx_transcript.clear();
  ctrl.step();
  plat.drainTx();
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::identify);
  CHECK(plat.tx_transcript.find(",0,0,0,0,0,0,0,") != std::string::npos);

  // Inject wrong UNIT_SEL after re-entry, then allow clean recovery.
  mock_arduino::advanceUs(1000000);
  runSteps(ctrl, plat, 200, 1000);
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::sample);
  plat.imu_regs[0x3B] = 0x00;  // wrong units
  mock_arduino::advanceUs(25000);
  ctrl.step();
  plat.drainTx();
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::identify);

  // Inject wrong CHIP_ID, then restore 0xA0 and confirm recovery.
  plat.imu_regs[0x00] = 0xFF;
  mock_arduino::advanceUs(1000000);
  ctrl.step();
  plat.drainTx();
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::identify);

  plat.imu_regs[0x00] = 0xA0;
  mock_arduino::advanceUs(1000000);
  plat.tx_transcript.clear();
  runSteps(ctrl, plat, 200, 1000);
  CHECK(ctrl.imuSensor().state() == dinoco::ImuSensor::State::sample);
  CHECK(plat.tx_transcript.find(",1,100,200,981,10,20,30,") != std::string::npos);
}

void testWheelEncoderWrapFaultsHalfTurnGapAndClockReset() {
  dinoco::WheelSensor wheel;
  int read_calls = 0;
  auto watchdog = []() {};

  // Forward wraparound: 4090 -> 5 (+11)
  auto s1 = wheel.poll(
      10000, true,
      [&](uint8_t, uint8_t* b, size_t) {
        ++read_calls;
        b[0] = 0x20;
        b[1] = (4090 >> 8) & 0x0F;
        b[2] = 4090 & 0xFF;
        return true;
      },
      watchdog);
  CHECK(s1.state == 'B' && s1.angle == 4090 && s1.delta == 0);

  auto s2 = wheel.poll(
      20000, true,
      [&](uint8_t, uint8_t* b, size_t) {
        b[0] = 0x20;
        b[1] = (5 >> 8) & 0x0F;
        b[2] = 5 & 0xFF;
        return true;
      },
      watchdog);
  CHECK(s2.state == 'V' && s2.angle == 5 && s2.delta == 11);

  // Reverse wraparound: 5 -> 4090 (-11)
  auto s3 = wheel.poll(
      30000, true,
      [&](uint8_t, uint8_t* b, size_t) {
        b[0] = 0x20;
        b[1] = (4090 >> 8) & 0x0F;
        b[2] = 4090 & 0xFF;
        return true;
      },
      watchdog);
  CHECK(s3.state == 'V' && s3.angle == 4090 && s3.delta == -11);

  // Half-turn ambiguity: 4090 - 2048 = 2042 -> must become 'B' with delta 0.
  auto s4 = wheel.poll(
      40000, true,
      [&](uint8_t, uint8_t* b, size_t) {
        b[0] = 0x20;
        b[1] = (2042 >> 8) & 0x0F;
        b[2] = 2042 & 0xFF;
        return true;
      },
      watchdog);
  CHECK(s4.state == 'B' && s4.angle == 2042 && s4.delta == 0);

  // Clock reset (non-increasing timestamp) -> must re-baseline ('B').
  auto s5 = wheel.poll(
      10000, true,
      [&](uint8_t, uint8_t* b, size_t) {
        b[0] = 0x20;
        b[1] = (2050 >> 8) & 0x0F;
        b[2] = 2050 & 0xFF;
        return true;
      },
      watchdog);
  CHECK(s5.state == 'B' && s5.angle == 2050 && s5.delta == 0);

  // A 45 ms loop gap still yields a valid delta.
  auto jitter = wheel.poll(
      55000, true,
      [&](uint8_t, uint8_t* b, size_t) {
        b[0] = 0x20;
        b[1] = (2055 >> 8) & 0x0F;
        b[2] = 2055 & 0xFF;
        return true;
      },
      watchdog);
  CHECK(jitter.state == 'V' && jitter.delta == 5);

  // Gap > 100 ms -> must re-baseline ('B').
  auto s6 = wheel.poll(
      160000, true,
      [&](uint8_t, uint8_t* b, size_t) {
        b[0] = 0x20;
        b[1] = (2060 >> 8) & 0x0F;
        b[2] = 2060 & 0xFF;
        return true;
      },
      watchdog);
  CHECK(s6.state == 'B' && s6.angle == 2060 && s6.delta == 0);

  // Bad magnet status -> 'M', clears baseline.
  auto s7 = wheel.poll(
      170000, true,
      [&](uint8_t, uint8_t* b, size_t) {
        b[0] = 0x10;
        b[1] = (2070 >> 8) & 0x0F;
        b[2] = 2070 & 0xFF;
        return true;
      },
      watchdog);
  CHECK(s7.state == 'M' && s7.status == 0x10 && s7.delta == 0);

  // Read error -> 'E', status -1, angle -1.
  auto s8 = wheel.poll(
      180000, true, [](uint8_t, uint8_t*, size_t) { return false; }, watchdog);
  CHECK(s8.state == 'E' && s8.status == -1 && s8.angle == -1 && s8.delta == 0);
  CHECK(read_calls == 1);
}

void testUartTxFullDropsNonBlockingAndExposesSequenceGap() {
  sim::SimPlatform plat;
  plat.tx_capacity = 90;  // Fits ~1-2 frames, forcing drops when not drained.
  plat.wheel_angle = 100;

  dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
  ctrl.setup(false);
  plat.drainTx();

  // Do NOT drain TX for 50 ms -> sequence counters still advance, frames drop.
  for (int i = 0; i < 50; ++i) {
    ctrl.step();
    mock_arduino::advanceUs(1000);
  }
  CHECK(ctrl.wheelSequence() >= 5);
  plat.drainTx();
  plat.tx_transcript.clear();

  // Drain again and step -> next emitted wheel sequence reflects the missed frames.
  mock_arduino::advanceUs(10000);
  ctrl.step();
  plat.drainTx();
  const auto lines = splitLines(plat.tx_transcript);
  CHECK(!lines.empty());
  CHECK(lines.front().rfind("W1,", 0) == 0);
  CHECK(lines.front().rfind("W1,0,", 0) != 0);
}

void testDriveAndWatchdog() {
#if UAMC_ENABLE_DRIVE
  // 1. Attach failure emits FAULT,UAMC,2,PWM_ATTACH and detaches any attached pin.
  {
    sim::SimPlatform plat;
    mock_servo::registry().fail_pin = 19;
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(true);
    CHECK(plat.tx_transcript.find("FAULT,UAMC,2,PWM_ATTACH\n") != std::string::npos);
    CHECK(!mock_servo::registry().pins[18].attached);
    CHECK(!mock_servo::registry().pins[19].attached);
  }

  // 2. Startup neutral (3s), valid commands, malformed commands, watchdog expiry,
  //    and bounded watchdog intervals during bus retries and I2C latency.
  {
    sim::SimPlatform plat;
    plat.bus_begin_succeeds = false;
    plat.bus_begin_latency_us = 15000;  // 15 ms per bus attempt
    plat.i2c_op_latency_us = 8000;      // 8 ms per I2C transaction

    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(true);

    // Neutral written immediately on attach.
    CHECK(mock_servo::registry().pins[18].attached);
    CHECK(mock_servo::registry().pins[19].attached);
    CHECK(mock_servo::registry().pins[18].last_us == 1500);
    CHECK(mock_servo::registry().pins[19].last_us == 1500);

    // Command before 3000 ms startup window must be ignored.
    plat.injectRx("S,0.5,0.5\n");
    runSteps(ctrl, plat, 100, 1000);
    CHECK(mock_servo::registry().pins[18].last_us == 1500);
    CHECK(mock_servo::registry().pins[19].last_us == 1500);

    // Advance past 3000 ms -> READY,UAMC,2,DRIVE banner emitted.
    while (plat.nowUs() < 3050000) {
      ctrl.step();
      plat.drainTx();
      mock_arduino::advanceUs(1000);
    }
    CHECK(plat.tx_transcript.find("READY,UAMC,2,DRIVE\n") != std::string::npos);

    // Let bus recover during active PWM operation.
    plat.bus_begin_succeeds = true;
    plat.injectRx("S,0.5,-0.5\n");
    ctrl.step();
    plat.drainTx();
    CHECK(mock_servo::registry().pins[18].last_us == 1875);
    CHECK(mock_servo::registry().pins[19].last_us == 1350);

    // Advance 150 ms via normal loop steps, then send malformed / overlong commands;
    // they must NOT change PWM or refresh watchdog.
    runSteps(ctrl, plat, 150, 1000);
    plat.injectRx("X,0.0,0.0\n");
    plat.injectRx("S,1.5,0.0\n");
    plat.injectRx("S,nan,0.0\n");
    plat.injectRx("S,0.0,0.0\rbad\n");
    plat.injectRx(std::string(70, 'A') + "\n");
    ctrl.step();
    plat.drainTx();
    CHECK(mock_servo::registry().pins[18].last_us == 1875);
    CHECK(mock_servo::registry().pins[19].last_us == 1350);

    // Advance another 160 ms (total > 300 ms since valid command) -> watchdog neutral!
    runSteps(ctrl, plat, 160, 1000);
    CHECK(mock_servo::registry().pins[18].last_us == 1500);
    CHECK(mock_servo::registry().pins[19].last_us == 1500);

    // Valid CRLF command works too.
    plat.injectRx("S,-0.25,0.5\r\n");
    ctrl.step();
    plat.drainTx();
    CHECK(mock_servo::registry().pins[18].last_us == 1313);
    CHECK(mock_servo::registry().pins[19].last_us == 1650);

    // Full steering travel changes only the servo pulse; throttle stays neutral.
    plat.injectRx("S,-1,0\n");
    ctrl.step();
    plat.drainTx();
    CHECK(mock_servo::registry().pins[18].last_us == 750);
    CHECK(mock_servo::registry().pins[19].last_us == 1500);
    plat.injectRx("S,1,0\n");
    ctrl.step();
    plat.drainTx();
    CHECK(mock_servo::registry().pins[18].last_us == 2250);
    CHECK(mock_servo::registry().pins[19].last_us == 1500);

    // Check max interval between watchdog checks across the entire run (<< 300 ms).
    int64_t max_gap_us = 0;
    for (size_t i = 1; i < plat.watchdog_checks.size(); ++i) {
      max_gap_us = std::max(max_gap_us,
                            plat.watchdog_checks[i] - plat.watchdog_checks[i - 1]);
    }
    CHECK(max_gap_us > 0);
    CHECK(max_gap_us < 50000);  // < 50 ms, well inside 300 ms watchdog window.
  }
#else
  sim::SimPlatform plat;
  dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
  ctrl.setup(false);
  plat.injectRx("S,1.0,1.0\n");
  runSteps(ctrl, plat, 20, 1000);
  CHECK(plat.tx_transcript.find("READY,UAMC,1,SENSORS\n") != std::string::npos);
  CHECK(mock_servo::registry().pins.empty());
#endif
}

std::size_t countOccurrences(const std::string& text, const std::string& needle) {
  std::size_t count = 0;
  for (std::size_t pos = text.find(needle); pos != std::string::npos;
       pos = text.find(needle, pos + needle.size())) {
    ++count;
  }
  return count;
}

// The host's handshake query: `Q` + newline. It must end any motion at once,
// never move an actuator, never keep a previous command alive, and make the
// banner come again once the startup neutral is over.
void testHandshakeQuery() {
  constexpr char kDriveBanner[] = "READY,UAMC,2,DRIVE\n";
#if UAMC_ENABLE_DRIVE
  auto& pins = mock_servo::registry().pins;
  // 1. A query during the startup neutral holds neutral; the one banner
  //    still comes only once startup completes.
  {
    sim::SimPlatform plat;
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(true);
    runSteps(ctrl, plat, 500, 1000);
    plat.injectRx("Q\n");
    runSteps(ctrl, plat, 100, 1000);
    CHECK(countOccurrences(plat.tx_transcript, kDriveBanner) == 0);
    CHECK(pins[18].last_us == 1500);
    CHECK(pins[19].last_us == 1500);
    while (plat.nowUs() < 3100000) {
      ctrl.step();
      plat.drainTx();
      mock_arduino::advanceUs(1000);
    }
    CHECK(countOccurrences(plat.tx_transcript, kDriveBanner) == 1);
  }

  // 2. After startup: the query ends motion, repeats the banner, and a
  //    later command works again. The watchdog is not refreshed by it.
  {
    sim::SimPlatform plat;
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(true);
    while (plat.nowUs() < 3100000) {
      ctrl.step();
      plat.drainTx();
      mock_arduino::advanceUs(1000);
    }
    CHECK(countOccurrences(plat.tx_transcript, kDriveBanner) == 1);

    plat.injectRx("S,0.5,0.5\n");
    runSteps(ctrl, plat, 20, 1000);
    CHECK(pins[18].last_us == 1875);
    CHECK(pins[19].last_us == 1650);

    plat.injectRx("Q\n");
    ctrl.step();
    plat.drainTx();
    CHECK(pins[18].last_us == 1500);
    CHECK(pins[19].last_us == 1500);
    runSteps(ctrl, plat, 5, 1000);
    CHECK(countOccurrences(plat.tx_transcript, kDriveBanner) == 2);

    // Neutral stays through the old command's watchdog window, and no
    // write ever moves off neutral after the query.
    const std::size_t steer_events = pins[18].history.size();
    const std::size_t esc_events = pins[19].history.size();
    runSteps(ctrl, plat, 400, 1000);
    CHECK(pins[18].last_us == 1500);
    CHECK(pins[19].last_us == 1500);
    for (std::size_t i = steer_events; i < pins[18].history.size(); ++i) {
      CHECK(pins[18].history[i].us == 1500);
    }
    for (std::size_t i = esc_events; i < pins[19].history.size(); ++i) {
      CHECK(pins[19].history[i].us == 1500);
    }

    plat.injectRx("S,-0.25,0.5\n");
    ctrl.step();
    plat.drainTx();
    CHECK(pins[18].last_us == 1313);
    CHECK(pins[19].last_us == 1650);

    // CRLF framing works. A later query is answered again.
    runSteps(ctrl, plat, 200, 1000);
    plat.injectRx("Q\r\n");
    ctrl.step();
    plat.drainTx();
    CHECK(pins[18].last_us == 1500);
    CHECK(pins[19].last_us == 1500);
    runSteps(ctrl, plat, 5, 1000);
    CHECK(countOccurrences(plat.tx_transcript, kDriveBanner) == 3);

    // A query right behind a banner (the host has not read it yet) still holds neutral but is
    // not answered twice: a second banner would read as a firmware reset.
    plat.injectRx("S,0.5,0.5\n");
    runSteps(ctrl, plat, 10, 1000);
    CHECK(pins[18].last_us == 1875);
    plat.injectRx("Q\n");
    runSteps(ctrl, plat, 5, 1000);
    CHECK(pins[18].last_us == 1500);
    CHECK(pins[19].last_us == 1500);
    CHECK(countOccurrences(plat.tx_transcript, kDriveBanner) == 3);
    runSteps(ctrl, plat, 150, 1000);
    plat.injectRx("Q\nQ\n");
    runSteps(ctrl, plat, 5, 1000);
    CHECK(countOccurrences(plat.tx_transcript, kDriveBanner) == 4);
  }

  // 3. Malformed lines that resemble the query keep their old behaviour:
  //    ignored, no banner, motion and watchdog untouched.
  {
    sim::SimPlatform plat;
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(true);
    while (plat.nowUs() < 3100000) {
      ctrl.step();
      plat.drainTx();
      mock_arduino::advanceUs(1000);
    }
    plat.injectRx("S,0.5,0.5\n");
    runSteps(ctrl, plat, 10, 1000);
    CHECK(pins[18].last_us == 1875);
    const std::size_t banners = countOccurrences(plat.tx_transcript, kDriveBanner);
    plat.injectRx("QQ\n");
    plat.injectRx("q\n");
    plat.injectRx("Q,1\n");
    plat.injectRx("Q \n");
    plat.injectRx("Q\rX\n");
    plat.injectRx(std::string(70, 'Q') + "\n");
    runSteps(ctrl, plat, 10, 1000);
    CHECK(pins[18].last_us == 1875);
    CHECK(pins[19].last_us == 1650);
    CHECK(countOccurrences(plat.tx_transcript, kDriveBanner) == banners);
    // Not refreshed: the watchdog still fires about 300 ms after the command.
    runSteps(ctrl, plat, 320, 1000);
    CHECK(pins[18].last_us == 1500);
    CHECK(pins[19].last_us == 1500);
  }

  // 4. A query when the transmit queue is full is answered later, not lost.
  {
    sim::SimPlatform plat;
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(true);
    while (plat.nowUs() < 3100000) {
      ctrl.step();
      plat.drainTx();
      mock_arduino::advanceUs(1000);
    }
    const std::size_t banners = countOccurrences(plat.tx_transcript, kDriveBanner);
    plat.injectRx("Q\n");
    for (int i = 0; i < 50; ++i) {  // never drained: the queue fills
      ctrl.step();
      mock_arduino::advanceUs(1000);
    }
    plat.tx_pending.clear();
    for (int i = 0; i < 5; ++i) {
      plat.drainTx();
      ctrl.step();
      mock_arduino::advanceUs(1000);
    }
    CHECK(countOccurrences(plat.tx_transcript, kDriveBanner) == banners + 1);
  }
#else
  // The sensors-only build has no outputs and no banner to repeat: the query
  // is ignored and the build keeps its one SENSORS banner.
  sim::SimPlatform plat;
  dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
  ctrl.setup(false);
  runSteps(ctrl, plat, 50, 1000);
  plat.injectRx("Q\n");
  runSteps(ctrl, plat, 3500, 1000);
  CHECK(countOccurrences(plat.tx_transcript, "READY,UAMC,1,SENSORS\n") == 1);
  CHECK(plat.tx_transcript.find(kDriveBanner) == std::string::npos);
  CHECK(mock_servo::registry().pins.empty());
#endif
}

void writeFile(const std::string& path, const std::string& content) {
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    std::cerr << "Failed to open output file: " << path << "\n";
    std::exit(2);
  }
  out.write(content.data(), static_cast<std::streamsize>(content.size()));
}

int emitScenarios(const std::string& dir) {
  // 1. Bus startup failure and recovery transcript.
  {
    sim::SimPlatform plat;
    plat.bus_begin_succeeds = false;
    plat.wheel_angle = 4085;
    plat.setImuSamples(12, -34, 981, 90, -180, 45);
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(false);
    runSteps(ctrl, plat, 400, 1000);
    plat.bus_begin_succeeds = true;
    runSteps(ctrl, plat, 2000, 1000);  // Past the 2 s IMU power-on guard.
    for (int i = 0; i < 6; ++i) {
      plat.wheel_angle = static_cast<uint16_t>((plat.wheel_angle + 10) % 4096);
      runSteps(ctrl, plat, 10, 1000);
    }
    writeFile(dir + "/bus_recovery.txt", plat.tx_transcript);
  }

  // 2. Encoder forward/reverse wraparound, half-turn ambiguity, and magnet fault.
  {
    sim::SimPlatform plat;
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(false);
    const uint16_t fwd_angles[] = {4086, 4095, 5, 15};
    for (uint16_t angle : fwd_angles) {
      plat.wheel_angle = angle;
      runSteps(ctrl, plat, 10, 1000);
    }
    const uint16_t rev_angles[] = {5, 4095, 4085};
    for (uint16_t angle : rev_angles) {
      plat.wheel_angle = angle;
      runSteps(ctrl, plat, 10, 1000);
    }
    // Half-turn jump -> 'B'
    plat.wheel_angle = static_cast<uint16_t>((plat.wheel_angle + 2048) % 4096);
    runSteps(ctrl, plat, 10, 1000);
    // Magnet fault -> 'M', then recovery -> 'B' then 'V'
    plat.wheel_status = 0x10;
    runSteps(ctrl, plat, 10, 1000);
    plat.wheel_status = 0x20;
    plat.wheel_angle = 100;
    runSteps(ctrl, plat, 10, 1000);
    plat.wheel_angle = 112;
    runSteps(ctrl, plat, 10, 1000);
    writeFile(dir + "/encoder_wrap_and_faults.txt", plat.tx_transcript);
  }

  // 3. Missed samples via bounded UART TX overflow.
  {
    sim::SimPlatform plat;
    plat.tx_capacity = 90;
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(false);
    plat.drainTx();
    plat.wheel_angle = 100;
    runSteps(ctrl, plat, 10, 1000);
    plat.wheel_angle = 110;
    runSteps(ctrl, plat, 10, 1000);
    // Stop draining TX for 30 ms so frames drop.
    for (int i = 0; i < 30; ++i) {
      if (i % 10 == 0) {
        plat.wheel_angle = static_cast<uint16_t>(plat.wheel_angle + 10);
      }
      ctrl.step();
      mock_arduino::advanceUs(1000);
    }
    plat.drainTx();
    plat.wheel_angle = 150;
    runSteps(ctrl, plat, 10, 1000);
    plat.wheel_angle = 160;
    runSteps(ctrl, plat, 10, 1000);
    writeFile(dir + "/missed_samples.txt", plat.tx_transcript);
  }

  // 4. Clock reset (controller reboot mid-stream).
  {
    sim::SimPlatform plat;
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(false);
    plat.wheel_angle = 200;
    runSteps(ctrl, plat, 10, 1000);
    plat.wheel_angle = 210;
    runSteps(ctrl, plat, 10, 1000);
    std::string combined = plat.tx_transcript;

    // Reboot controller (clock resets to 0).
    plat.reset();
    dinoco::DinocoController<sim::SimPlatform> rebooted(plat);
    rebooted.setup(false);
    plat.wheel_angle = 500;
    runSteps(rebooted, plat, 10, 1000);
    plat.wheel_angle = 510;
    runSteps(rebooted, plat, 10, 1000);
    combined += plat.tx_transcript;
    writeFile(dir + "/clock_reset.txt", combined);
  }

  // 5. Variant banner transcript.
  {
    sim::SimPlatform plat;
    dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
    ctrl.setup(UAMC_ENABLE_DRIVE != 0);
    runSteps(ctrl, plat, 3100, 1000);
    writeFile(dir + "/banner_variant.txt", plat.tx_transcript);
  }

  return 0;
}

}  // namespace

void testSampleCadenceHoldsUnderLoopOverhead() {
  // On the bench each loop took about 3 ms (delay(1) plus I2C), which
  // stretched the 10/20 ms periods to 12/24 ms. Rates must hold anyway.
  sim::SimPlatform plat;
  plat.setImuSamples(1, 2, 981, 3, 4, 5);
  dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
  ctrl.setup(false);
  runSteps(ctrl, plat, 1000, 3000);  // Settle past the IMU power-on guard.

  const uint32_t wheel_start = ctrl.wheelSequence();
  const uint32_t imu_start = ctrl.imuSequence();
  runSteps(ctrl, plat, 2000, 3000);  // Six seconds of loops.
  const uint32_t wheel_frames = ctrl.wheelSequence() - wheel_start;
  const uint32_t imu_frames = ctrl.imuSequence() - imu_start;
  CHECK(wheel_frames >= 599 && wheel_frames <= 601);
  CHECK(imu_frames >= 299 && imu_frames <= 301);
}

void testCadenceResyncsAfterStallWithoutBurst() {
  sim::SimPlatform plat;
  dinoco::DinocoController<sim::SimPlatform> ctrl(plat);
  ctrl.setup(false);
  runSteps(ctrl, plat, 100, 1000);

  // A 100 ms stall must not be repaid with a burst of back-to-back samples.
  mock_arduino::advanceUs(100000);
  const uint32_t wheel_before = ctrl.wheelSequence();
  const uint32_t imu_before = ctrl.imuSequence();
  runSteps(ctrl, plat, 5, 1000);
  CHECK(ctrl.wheelSequence() - wheel_before == 1);
  CHECK(ctrl.imuSequence() - imu_before == 1);
  runSteps(ctrl, plat, 100, 1000);
  CHECK(ctrl.wheelSequence() - wheel_before == 11);
  CHECK(ctrl.imuSequence() - imu_before == 6);
}

int main(int argc, char** argv) {
  if (argc == 3 && std::string(argv[1]) == "--emit-dir") {
    return emitScenarios(argv[2]);
  }

  testBusStartupFailureAndRecovery();
  testImuBoundedOneStepPerLoopAndRecovery();
  testWheelEncoderWrapFaultsHalfTurnGapAndClockReset();
  testUartTxFullDropsNonBlockingAndExposesSequenceGap();
  testDriveAndWatchdog();
  testHandshakeQuery();
  testSampleCadenceHoldsUnderLoopOverhead();
  testCadenceResyncsAfterStallWithoutBurst();

  if (g_failures != 0) {
    std::cerr << g_failures << " firmware test assertion(s) failed.\n";
    return 1;
  }
  std::cout << "All C++ firmware tests passed (UAMC_ENABLE_DRIVE="
            << UAMC_ENABLE_DRIVE << ").\n";
  return 0;
}
