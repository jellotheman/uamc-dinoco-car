# Occupancy of one named zone (ring yield zone, junction exit, crossing).
# Values match the existing Basic coverage constants.
uint8 UNKNOWN=0
uint8 CLEAR=1
uint8 OCCUPIED=2

string zone_id
uint8 occupancy
float32 confidence
# Fraction of the zone the source observed, 0 to 1. Only observed Clear resolves it.
float32 coverage
