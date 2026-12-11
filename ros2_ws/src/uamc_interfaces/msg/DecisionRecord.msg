# Per-tick arbiter output (D1): every live handler's proposal and the winning choice,
# so a recording shows why the car did what it did.
std_msgs/Header header
RunIdentity identity
string task_id
string course_revision
uint32 epoch
HandlerProposal[] proposals
# Lowest cap wins; speed_capped is false if no handler proposed one.
bool speed_capped
float64 speed_cap_mps
string cap_owner
# Strongest hold wins.
bool hold
string hold_owner
# One path owner: a maneuver handler, or "lane" or "course" when none is active.
string path_owner
string reference_source
string reason
