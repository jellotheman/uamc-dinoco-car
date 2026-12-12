# Test data

- `Competition_track_graph.graphml`: the TechFest / BFMC route graph, unmodified.
  SHA-256 `4e946838644cece6fc993d156f610e38781b2a67100573b6e21ff7cc62dc4117`.
  Downloaded from the
  [TechFest racetrack site](https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/279ac0027eee0e67d8ff53882ee80601/Competition_track_graph.graphml);
  it matches the file in the original
  [BFMC documentation](https://github.com/ECC-BFMC/Documentation/blob/master/source/racetrack/Competition_track_graph.graphml).
  Copyright (c) 2019 Bosch Engineering Center Cluj and BFMC organizers, MIT
  licence: see `LICENSE-techfest-graph.txt`.
- `practice_intermediate_section_overlay.yaml`: **practice data** written by
  the team for a section of that graph (junction, roundabout, two bays).
  It is not organiser data and not measured on an arena.
- `practice_basic_graph.graphml` + `practice_basic_overlay.yaml` and
  `practice_qualification_graph.graphml` + `practice_qualification_overlay.yaml` (T8f-d):
  **practice data**, the two small rehearsal courses the simulator and the scorers use for
  Basic Heat (one straight lane from x = -0.5 to 7.15 m with a stop line at x = 1.15, a crosswalk at
  x = 2.30 (0.27 m) and a finish line at x = 6.00) and Qualification (a straight, a left arc of
  radius 1.5 m and 0.75 rad drawn as 38 chords of at most 0.02 rad, a straight). Written by the
  team, not organiser data; the graphs are not the TechFest graph (their node 1 is the lane's
  start, edge IDs 1, 2, ...). `uamc_sim/config/course_basic.json` and `course_qualification.json`
  say how they are drawn.
