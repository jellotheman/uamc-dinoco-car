# v2 Deslop review — 2026-12-05

On 2026-12-05, the team asked for a whole-codebase cleanup on top of
v2 commit fb41c43. The review used the merge base with origin/master,
decc82b, to identify branch code and a separate working-tree snapshot to
distinguish seven pre-existing edits from the cleanup.

Three Terra agents reviewed the code under one standard. Controls covered
authority, mission, tracking and interfaces. Platform covered bringup,
simulation and repository tooling. Sensing covered assessment, perception,
operator and firmware.

The shared rule was to keep private logic direct and retain checks at
each input boundary. The independent review found that the similar
freshness checks in perception, the operator view, motion authority and the
simulator adapter have distinct responsibilities. Source timestamps and
steady-clock receipt times describe different kinds of staleness.
Controls required no edits. The December 5 pass inlined one single-use
paint-spacing helper in bringup and computed the red/blue minimum once in
course paint classification. The independent reviewer checked that both
expressions and their evaluation order were preserved. A byte comparison
confirmed that the seven starting edits were preserved.

See the [system interface contracts](../design/interface-control.md#shared-conventions)
and the [Basic Heat rehearsal record](2026-12-04-basic-heat-rehearsal.md)
for the behavior and evidence preserved by the cleanup.

## Verification on 2026-12-05

- A scratch ROS build succeeded for all nine packages. Colcon reported 173
  test entries, with zero errors, failures or skips.
- S6 and S7 nominal recordings for Qualification and Basic Heat all passed
  offline scoring. Headless replay validated the recorded schemas and
  started playback for S6 Qualification and S7 Basic Heat. The replay check
  covered startup and shutdown.
- The default sensor build and the opt-in legacy PWM build both compiled
  for ESP32 Dev Module with Arduino core 3.3.7. This was a compile check.
