# Provenance common to every typed observation (IF-OBSERVATIONS). The enclosing
# message's header carries the acquisition stamp and the frame of its geometry.
uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_CAMERA=1
uint8 SOURCE_LIDAR=2
uint8 SOURCE_WIFI=3
uint8 SOURCE_TRUTH=4
uint8 SOURCE_FUSED=5

uint8 source
# Producing node or feed name, for example "observation_node" or "truth_observer".
string source_id
# Original input samples this observation was derived from (image, scan).
SourceRef[] inputs
# False when the producer is unhealthy or the input unusable; items are then not to be used.
bool valid
string reason
