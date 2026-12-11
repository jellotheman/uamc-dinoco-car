# Signal state per movement. Unknown is explicit and means hold (REQ-ROUTE-02).
# Camera, organiser Wi-Fi feed and truth observer publish this same type.
std_msgs/Header header
ObservationMeta meta
SignalState[] signals
