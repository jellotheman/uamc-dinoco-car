# Generic task state for the live run (D4, IF-STATE). Replaces the Basic-only
# BasicStateV2 once T3b migrates mission, authority, scorers and the operator.
# Qualification and Basic fit as follows (T3b ports them without behaviour change):
#   task_id        "obstacle_stop" (Qualification) or "basic_heat" (the action goal's task).
#   handler        the task policy name today; the active rule handler or maneuver in T4.
#   phase          the phase name (Basic: APPROACH_STOP ... FAULT; Qualification: free text).
#   phase_id       task-defined number, part of the epoch key (a change starts a new epoch).
#                  Basic: the BasicStateV2 phase constants. Route tasks: the ParkingPhase while the
#                  parking handler is live, 1 for route_finish, 0 otherwise. Qualification: 0.
#                  `phase` is the name for people; `phase_id` is the number a task's tests pin.
#   state          generic hold-engine state, mirroring TaskPolicy Travel/Hold/Finish/Fault.
#   epoch          counter that only goes up. Basic's reference_since change becomes epoch + 1.
#   epoch_since    when the current epoch's reference began (Basic: reference_since).
#   sources        named provenance (Basic: camera_source as "camera", scan_source as "scan").
#   evidence_coverage  coverage of the evidence the last decision relied on (Basic: bypass_coverage).
# Within one epoch, handler, phase_id and hold may not change; epoch may not go down.
# phase_id and progress_m may rise, fall or repeat across epochs (a roundabout re-yield, a retry).
uint8 STATE_TRAVEL=0
uint8 STATE_HOLD=1
uint8 STATE_FINISH=2
uint8 STATE_FAULT=3
uint8 FINISH_NOT_REACHED=0
uint8 FINISH_IN_BAND=1
uint8 FINISH_PROVEN=2
uint8 COVERAGE_UNKNOWN=0
uint8 COVERAGE_CLEAR=1
uint8 COVERAGE_OCCUPIED=2

# Production stamp of this state. frame_id is base_link, as for BasicStateV2.
std_msgs/Header header
RunIdentity identity
string task_id
# Course revision (course snapshot checksum) the run's edge, landmark and zone IDs refer to.
string course_revision
string handler
string phase
uint16 phase_id
uint8 state
# The mission's commanded hold for this decision.
bool hold
uint32 epoch
builtin_interfaces/Time epoch_since
float64 progress_m
# Route cursor from RouteProgress; edge IDs come from the course overlay. Empty and
# false when the task has no route (Qualification, Basic).
string route_edge_id
float64 route_s_m
bool route_valid
# Runtime state only. The task definition (required inputs, finish rule, start pose,
# handler list) is configuration owned by the task registry, not a message.
# reverse_allowed: the active handler currently permits negative speed (parking only).
bool reverse_allowed
# Whether the task's finish rule is met now: in band awaiting dwell, or proven.
uint8 finish_status
NamedSourceRef[] sources
uint8 evidence_coverage
# Why this phase, hold or fault (the existing reason strings).
string reason
