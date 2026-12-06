# Basic task phase and source provenance for the live run.
# camera_source.stamp carries the camera image that defined the reported course or bypass-candidate evidence; in WaitBypass and Bypass phases it is the lane observation that defined the checked bypass path.
uint8 APPROACH_STOP=0
uint8 STOP_INTERSECTION=1
uint8 APPROACH_CROSSWALK=2
uint8 YIELD_CROSSWALK=3
uint8 APPROACH_OBSTRUCTION=4
uint8 WAIT_BYPASS=5
uint8 BYPASS=6
uint8 VERIFY_LANE_RETURN=7
uint8 APPROACH_FINISH=8
uint8 STOP_AT_FINISH=9
uint8 FAULT=10
uint8 UNKNOWN=0
uint8 CLEAR=1
uint8 OCCUPIED=2
std_msgs/Header header
RunIdentity identity
uint8 phase
bool hold
float64 progress_m
builtin_interfaces/Time reference_since
SourceRef camera_source
SourceRef scan_source
uint8 bypass_coverage
string reason
