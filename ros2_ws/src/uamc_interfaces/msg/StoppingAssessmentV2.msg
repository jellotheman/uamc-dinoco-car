# Header carries the scan acquisition stamp in base_link.
std_msgs/Header header
RunIdentity identity
SourceRef request_source
# The stamp of the request's reference source, whichever source the request names (the field
# name predates the other sources; renaming it would break archived recordings).
SourceRef lane_source
float64 steering_rad
uint8 UNKNOWN=0
uint8 CLEAR=1
uint8 OCCUPIED=2
uint8 coverage
float64 horizon_m
float64 contact_travel_m
float64 nearest_separation_m
string reason
