#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <utility>

namespace uamc::sensor_bridge
{

struct ClockMapperConfig
{
  /// Sliding window for the lower envelope. Long enough to contain several
  /// minimum-latency samples, short enough to follow crystal drift
  /// (tens of ppm = well under 1 ms per window).
  int64_t window_ns{5'000'000'000};
  /// Host silence after which the mapping is discarded and re-learned.
  int64_t silence_reset_ns{1'000'000'000};
  /// Observations needed after a (re)start before the mapping counts as ready.
  /// One sample carries that frame's full USB latency; the minimum over several
  /// samples is a real estimate. 10 frames is about 0.1 s of IMU stream.
  int min_observations{10};
};

/// Maps the ESP32 microsecond clock onto the host steady clock:
///   mapped_ns = esp32_us * 1000 + offset,
///   offset    = min over the window of (host_receipt_ns - esp32_us * 1000).
/// Receipt delay is never negative, so the minimum is the best estimate of the
/// true offset and USB jitter does not move stamps. Not ready until
/// `min_observations` frames have been seen since the last (re)start; resets itself on a backwards ESP32 clock or long silence.
class ClockMapper
{
public:
  explicit ClockMapper(ClockMapperConfig config = {}) : config_(config) {}

  /// Feed every telemetry frame (IMU and wheel share the ESP32 clock).
  void observe(int64_t esp32_us, int64_t host_receipt_ns);

  /// Forget everything, e.g. on a boot banner.
  void reset();

  bool ready() const { return observations_ >= config_.min_observations; }

  /// Mapped host-steady time of an ESP32 sample time, or nullopt if not ready.
  std::optional<int64_t> map(int64_t esp32_us) const;

private:
  ClockMapperConfig config_;
  // Monotonic deque of (host_receipt_ns, offset_ns) with increasing offsets.
  std::deque<std::pair<int64_t, int64_t>> window_;
  int observations_{0};
  int64_t last_esp32_us_{0};
  int64_t last_host_ns_{0};
};

}  // namespace uamc::sensor_bridge
