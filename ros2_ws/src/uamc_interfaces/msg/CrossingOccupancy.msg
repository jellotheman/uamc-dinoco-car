# ARCHIVED (T8f-c): recordings made before T8f-c carry this on /perception/crossing_occupancy.
# The LiDAR check of the Basic conflict areas is now ZoneObservation on /perception/zones (one
# zone per area, by the session's zone IDs). Kept only so score_basic and replay can read those
# recordings; remove it when archived recordings are decoded from frozen schemas under
# docs/archive (the removal condition of the other archived messages).
# Original scan acquisition stamp with assessment in base_link at that time.
std_msgs/Header header
builtin_interfaces/Time camera_stamp
bool valid
uint8 UNKNOWN=0
uint8 CLEAR=1
uint8 OCCUPIED=2
bool intersection_observed
uint8 intersection_coverage
bool crosswalk_observed
uint8 crosswalk_coverage
string reason
