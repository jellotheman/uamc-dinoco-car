#pragma once

#include <cstdint>

namespace dinoco {

// Single bus state managing initial I2C setup and bounded periodic retries.
class BusState {
 public:
  enum class State { uninitialized, ready, retry_wait };

  static constexpr int64_t kDefaultRetryIntervalUs = 500000;  // 500 ms

  explicit BusState(int64_t retry_interval_us = kDefaultRetryIntervalUs)
      : retry_interval_us_(retry_interval_us) {}

  State state() const { return state_; }
  bool ready() const { return state_ == State::ready; }
  int64_t nextRetryUs() const { return next_retry_us_; }

  // Performs at most one bounded bus-setup attempt when uninitialized or due.
  // Returns true only on the transition into `ready`.
  template <typename BeginFn, typename WatchdogFn>
  bool update(int64_t now_us, BeginFn&& begin_bus, WatchdogFn&& check_watchdog) {
    if (state_ == State::ready) {
      return false;
    }
    if (state_ == State::retry_wait && now_us < next_retry_us_) {
      return false;
    }
    check_watchdog();
    const bool ok = begin_bus();
    check_watchdog();
    if (ok) {
      state_ = State::ready;
      next_retry_us_ = 0;
      return true;
    }
    state_ = State::retry_wait;
    next_retry_us_ = now_us + retry_interval_us_;
    return false;
  }

 private:
  int64_t retry_interval_us_;
  State state_ = State::uninitialized;
  int64_t next_retry_us_ = 0;
};

}  // namespace dinoco
