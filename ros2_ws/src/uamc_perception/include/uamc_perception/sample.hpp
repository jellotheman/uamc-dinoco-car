#ifndef UAMC_PERCEPTION__SAMPLE_HPP_
#define UAMC_PERCEPTION__SAMPLE_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <utility>

#include "builtin_interfaces/msg/time.hpp"

namespace uamc
{
using SteadyClock = std::chrono::steady_clock;
using builtin_interfaces::msg::Time;

// ROS time bounds original source age. Steady time bounds advancement
// during a pause or while a publisher repeats an unchanged source stamp.
inline int64_t stamp_ns(const Time & stamp)
{
  return int64_t{stamp.sec} * 1000000000 + stamp.nanosec;
}

inline bool current_stamp(const Time & stamp, int64_t ros_now, double timeout)
{
  const int64_t source = stamp_ns(stamp);
  constexpr int64_t simulated_clock_skew_ns = 25000000;
  return source > 0 && source <= ros_now + simulated_clock_skew_ns &&
    ros_now - source <= timeout * 1e9;
}

template<typename Message>
struct Sample
{
  void update(Message update, const Time & original)
  {
    if (stamp_ns(original) <= stamp_ns(stamp)) {
      return;
    }
    stamp = original;
    value = std::move(update);
    received = SteadyClock::now();
  }

  bool current(int64_t ros_now, double limit) const
  {
    return value && current_stamp(stamp, ros_now, limit) &&
      std::chrono::duration<double>(SteadyClock::now() - received).count() <= limit;
  }

  std::optional<Message> value;
  Time stamp{};
  SteadyClock::time_point received;
};
}  // namespace uamc

#endif  // UAMC_PERCEPTION__SAMPLE_HPP_
