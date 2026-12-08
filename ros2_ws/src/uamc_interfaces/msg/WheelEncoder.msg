# Raw physical wheel-encoder frame from the ESP32 sensor bridge.
# header.stamp is the ESP32 sample time mapped onto ROS time (acquisition time,
# not receipt time). header.frame_id is the base frame.
std_msgs/Header header
# ESP32 frame sequence number (wraps at 2^32).
uint32 sequence
# Encoder state, one character: E sensor error, M no magnet,
# B baseline (first frame after a reset), V valid delta.
string state
# AS5600 magnet status bits; -1 when the frame did not carry a value.
int32 magnet_status
# 12-bit angle, 0..4095; -1 when absent.
int32 raw_counts
# Signed counts since the previous frame. Meaningful only when delta_valid.
int32 delta_counts
bool delta_valid
# True when shaft_rad_s is a continuous measurement (state V, consecutive
# sequence, 0 < interval <= 30 ms). False means no speed, not zero speed.
bool rate_valid
# Signed sensor-shaft rate in the sensor's own sign convention; 0.0 unless rate_valid.
float64 shaft_rad_s
# Cumulative number of wheel-sequence discontinuities since the bridge started.
uint32 sequence_gaps
