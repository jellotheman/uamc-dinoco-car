# A landmark the car saw or crossed, from any source (lane image, detector, truth observer).
# The course matcher snaps s to it when landmark_id names a known overlay landmark (D3).
uint8 KIND_UNKNOWN=0
uint8 KIND_STOP_LINE=1
uint8 KIND_CROSSWALK=2
uint8 KIND_SIGN=3
uint8 KIND_FINISH=4
uint8 KIND_BAY=5
uint8 EVENT_OBSERVED=0
uint8 EVENT_CROSSED=1

# Acquisition stamp of the observation; ahead_m, lateral_m and yaw_rad are in this
# header's frame (base_link at that time), as for CourseFeatures.
std_msgs/Header header
# Overlay landmark ID, empty if the observation could not be associated.
string landmark_id
uint8 kind
# EVENT_CROSSED: the rear-axle origin is at the landmark now (ahead_m is 0).
uint8 event
ObservationMeta meta
# Body-relative measurement: forward from the rear axle, left positive, radians.
bool ahead_valid
float64 ahead_m
float64 lateral_m
float64 yaw_rad
float64 ahead_variance_m2
# Along-route position of the landmark when the source states it (truth observer).
bool along_route_valid
string edge_id
float64 s_m
float64 s_variance_m2
float32 confidence
