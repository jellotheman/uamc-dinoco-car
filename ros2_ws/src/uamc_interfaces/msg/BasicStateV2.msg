# Basic task phase and source provenance for the live run.
# WaitBypass and the first Bypass decision reference the checked candidate's lane image and scan. Subsequent Bypass decisions reference current course-feature and scan observations, not a repeated path clearance check.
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
