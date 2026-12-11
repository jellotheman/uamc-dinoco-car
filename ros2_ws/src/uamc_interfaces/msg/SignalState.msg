# The indicated state of one traffic signal for the movement it controls.
uint8 UNKNOWN=0
uint8 RED=1
uint8 YELLOW=2
uint8 GREEN=3

# Overlay IDs: the controlled movement and the signal head that shows it.
string movement_id
string signal_id
uint8 state
float32 confidence
# When the current state began, if observed; zero if unknown.
builtin_interfaces/Time state_since
