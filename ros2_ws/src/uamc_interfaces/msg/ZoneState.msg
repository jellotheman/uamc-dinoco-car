# Occupancy of one named conflict area (see ZoneObservation). The values are the one
# unknown/clear/occupied definition (uamc_assessment::Coverage; mission pins them).
uint8 UNKNOWN=0
uint8 CLEAR=1
uint8 OCCUPIED=2

string zone_id
uint8 occupancy
float32 confidence
# Fraction of the zone the source observed, 0 to 1. Only observed Clear resolves it.
float32 coverage
