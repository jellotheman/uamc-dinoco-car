# One rule handler's proposal in a tick (D1). Constraint handlers only slow or hold;
# maneuver handlers can also own the path.
uint8 KIND_CONSTRAINT=0
uint8 KIND_MANEUVER=1

string handler_id
uint8 kind
string phase
# Overlay ID of the course feature the handler acts on (stop line, signal, zone, bay).
string feature_id
bool has_speed_cap
float64 speed_cap_mps
bool hold
# The maneuver asks to own the path.
bool wants_path
# The handler has finished and can be removed.
bool done
string reason
