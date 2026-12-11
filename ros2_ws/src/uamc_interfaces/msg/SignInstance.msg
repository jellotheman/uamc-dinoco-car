# One confirmed sign. Mission binds it to the next matching overlay landmark
# and never uses its range as a stop distance (D5).
# Class name from the detector's class list (model configuration).
string sign_class
# Overlay landmark ID it was associated with, empty if none.
string landmark_id
float32 confidence
# Frames agreeing out of the voting window (signs: 3 of 5).
uint8 votes
uint8 vote_window
# Range from known size or LiDAR, forward-left polar in the header's frame.
bool range_valid
float64 range_m
float64 range_variance_m2
float64 bearing_rad
