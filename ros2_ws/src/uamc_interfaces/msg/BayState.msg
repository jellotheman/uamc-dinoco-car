# Availability and relative geometry of one parking bay.
uint8 UNKNOWN=0
uint8 FREE=1
uint8 OCCUPIED=2

string bay_id
uint8 occupancy
float32 confidence
# Fraction of the bay region the source observed, 0 to 1.
float32 coverage
# Bay centre pose in the header's frame, valid when pose_valid.
bool pose_valid
geometry_msgs/PoseWithCovariance pose
