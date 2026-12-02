# Header carries the scan acquisition stamp in base_link.
std_msgs/Header header
string session_id
string arm_id
string run_id
builtin_interfaces/Time request_stamp
builtin_interfaces/Time lane_stamp
float64 steering_rad
uint8 UNKNOWN=0
uint8 CLEAR=1
uint8 OCCUPIED=2
uint8 coverage
float64 horizon_m
float64 contact_travel_m
float64 nearest_separation_m
string reason
