# One tracked object (pedestrian doll, obstacle car, other vehicle) relative to the car.
uint8 CLASS_UNKNOWN=0
uint8 CLASS_CAR=1
uint8 CLASS_PEDESTRIAN=2
uint8 CLASS_OBSTACLE=3

uint8 object_class
# Stable while the object is tracked, 0 if untracked.
uint32 track_id
float32 confidence
# Pose in the header's frame; position covariance from range accuracy.
geometry_msgs/PoseWithCovariance pose
# Observed velocity in the header's frame; absent unless velocity_valid (unknown is not still).
bool velocity_valid
geometry_msgs/Vector3 velocity
