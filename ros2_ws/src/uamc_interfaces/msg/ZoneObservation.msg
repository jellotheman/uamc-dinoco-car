# Whether conflict areas are clear: the one "is the conflict area clear?" message (T8f-c). One
# ZoneState per area the source observed, keyed by ID: an overlay zone (ring yield zone, junction
# exit), a crosswalk, or the conflict area beyond a stop line. An area the source did not observe
# this time is absent. Producers: the truth observer (sim, course sessions) and the LiDAR region
# check in stopping_assessment (Basic: the intersection and crosswalk areas, anchored on the
# camera's marks, by the session's zone IDs; meta.inputs is the camera image, then the scan).
std_msgs/Header header
ObservationMeta meta
ZoneState[] zones
