"""Topic groups shared by the practice launch, the replay launch and the scorer (T8f-a, audit
finding 8). The detector and observation topic names live in `uamc_sim.truth_config`, with the
truth observer's; the groups below were each written out in two or three places and had begun
to drift (review N8). The recorder's own list and the replay's list stay separate on purpose: a
recording holds commands and the clock that a replay must not play back."""

from uamc_sim import truth_config

# A course session (sim only) also records the lamp truth, the truth observer's observations and
# the localization topics; replay carries them when the recording has them.
COURSE_TOPICS = ('/sim/signal_truth', *truth_config.TOPICS, *truth_config.LOCALIZATION_TOPICS)

# What the mission publishes about the task and its per-tick decisions; a course scorer reads them.
TASK_TOPICS = ('/mission/task_state', '/mission/decision_record')

# The Basic mission's diagnostics (course marks seen by the camera, the LiDAR check of the two
# conflict areas, published as zones).
BASIC_DIAGNOSTICS = ('/perception/course_features', '/perception/zones')
# A replay of an older recording may also hold the archived crossing check (CrossingOccupancy,
# before T8f-c) and the archived Basic state (before TaskState).
ARCHIVED_BASIC_DIAGNOSTICS = (
    *BASIC_DIAGNOSTICS, '/perception/crossing_occupancy', '/mission/basic_state')

# What a course scorer reads of a course session.
SCORER_COURSE_TOPICS = (*COURSE_TOPICS, *TASK_TOPICS)
