# Raw physical wheel-encoder frame from the ESP32 sensor bridge.
# header.stamp is the ESP32 sample time mapped onto ROS time (acquisition time,
# not receipt time). header.frame_id is the base frame.
#
# Absent-value convention: every measurement that a frame may not carry has its own
# *_valid flag. The value field is 0 whenever its flag is false, and 0 then means
# "not measured", never a reading.
std_msgs/Header header
# ESP32 frame sequence number (wraps at 2^32).
uint32 sequence

# Encoder state reported by the ESP32.
uint8 STATE_ERROR=0           # sensor read error
uint8 STATE_MISSING_MAGNET=1  # magnet not detected
uint8 STATE_BASELINE=2        # first frame after a reset
uint8 STATE_VALID=3           # valid delta since the previous frame
uint8 state

# AS5600 magnet status bits.
bool magnet_status_valid
uint8 magnet_status
# 12-bit angle, 0..4095.
bool raw_counts_valid
uint16 raw_counts
# Signed counts since the previous frame (state VALID only).
bool delta_valid
int32 delta_counts
# True when shaft_rad_s is a continuous measurement (state VALID, consecutive
# sequence, 0 < interval <= 30 ms). False means no speed, not zero speed.
bool rate_valid
# Signed sensor-shaft rate in the sensor's own sign convention.
float64 shaft_rad_s
