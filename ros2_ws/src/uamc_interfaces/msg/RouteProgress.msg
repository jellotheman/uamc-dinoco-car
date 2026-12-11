# Route-relative pose from the course matcher (D3, IF-STATE): edge, distance along it,
# sideways offset and heading error, with the age and size of the last correction.
# Edge IDs come from the course overlay. The map -> odom transform is published separately.
uint8 UNINITIALISED=0
uint8 ACQUIRING=1
uint8 LOCALISED=2
uint8 DEAD_RECKONING=3
uint8 LOST=4

# Stamp of the odometry the pose was computed for. frame_id is "map".
std_msgs/Header header
string course_revision
string route_id
string edge_id
# Distance along the edge from its start, metres.
float64 s_m
float64 s_variance_m2
# Distance along the whole route (the course reference's arc length, T2's one parameterisation).
# The same position as edge_id and s_m, for consumers that work on the route as a whole.
float64 route_s_m
# Left of the edge direction positive. Valid only while the lane tracker supplies it.
bool d_valid
float64 d_m
# Vehicle heading minus edge tangent, radians. Valid only with d_valid.
bool psi_valid
float64 psi_rad
uint8 status
# No correction has been applied if correction_stamp is zero.
builtin_interfaces/Time correction_stamp
float64 correction_age_s
float64 correction_size_m
string correction_landmark_id
# Landmark snaps applied and rejected by the jump gate since the run started.
uint32 snaps_accepted
uint32 snaps_rejected
# True while corrections are frozen during a maneuver (parking runs bay-relative).
bool frozen
# Why the status is not LOCALISED, or why the last candidate snap was rejected.
string reason
