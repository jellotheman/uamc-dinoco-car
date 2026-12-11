"""Traffic light timing (sim only): which lamp is lit at a given sim time.

A schedule is an ordered list of phases (state, duration). It repeats unless
`repeat` is false, in which case the last phase holds. Time is seconds of sim
time since the scheduler started, so a scenario is deterministic.
"""
from dataclasses import dataclass

STATES = ('red', 'yellow', 'green')


class ScheduleError(ValueError):
    """A schedule that cannot be followed."""


@dataclass(frozen=True)
class Phase:
    state: str
    duration_s: float


@dataclass(frozen=True)
class Schedule:
    phases: tuple
    repeat: bool = True
    offset_s: float = 0.0

    @property
    def cycle_s(self):
        return sum(p.duration_s for p in self.phases)

    def at(self, t_s):
        """(state, since_s): the lit state at time t_s and when it began."""
        t = t_s + self.offset_s
        if self.repeat:
            cycles, t = divmod(t, self.cycle_s)
            base = cycles * self.cycle_s
        else:
            base = 0.0
            t = max(t, 0.0)
        elapsed = 0.0
        for phase in self.phases:
            if t < elapsed + phase.duration_s:
                return phase.state, base + elapsed - self.offset_s
            elapsed += phase.duration_s
        # Not repeating and past the end: the last phase holds.
        last = self.phases[-1]
        return last.state, base + elapsed - last.duration_s - self.offset_s


def parse_schedule(spec):
    """Build a Schedule from manifest data; every problem is an error."""
    phases = []
    for item in spec.get('phases', ()):
        state, duration = item['state'], float(item['duration_s'])
        if state not in STATES:
            raise ScheduleError(f"Unknown light state '{state}'")
        if not duration > 0.0:
            raise ScheduleError('Phase durations must be positive')
        phases.append(Phase(state, duration))
    if not phases:
        raise ScheduleError('A schedule needs at least one phase')
    return Schedule(tuple(phases), bool(spec.get('repeat', True)),
                    float(spec.get('offset_s', 0.0)))


class SignalBank:
    """Desired and applied state of every signal head.

    `tick` says which heads must change (the node then drives the lamps, which
    takes wall time); `confirm` records that a change is on screen. Movements
    share the state of their head: one physical head controls each signal's
    movements (D11 reports it per movement).
    """

    def __init__(self, schedules, movements):
        self.schedules = dict(schedules)
        self.movements = {sid: tuple(m) for sid, m in movements.items()}
        if set(self.schedules) != set(self.movements):
            raise ScheduleError('Schedules and movements must cover the same signals')
        self._requested = {}
        self._applied = {}

    def tick(self, t_s):
        """[(signal_id, state)] for every head whose scheduled state is not yet requested."""
        changes = []
        for sid, schedule in self.schedules.items():
            state, _ = schedule.at(t_s)
            if self._requested.get(sid) != state:
                self._requested[sid] = state
                changes.append((sid, state))
        return changes

    def confirm(self, signal_id, state, t_s):
        self._applied[signal_id] = (state, t_s)

    def applied(self):
        """[(movement_id, signal_id, state or None, since_s)] for the lit state."""
        rows = []
        for sid, movement_ids in self.movements.items():
            state, since = self._applied.get(sid, (None, 0.0))
            rows.extend((m, sid, state, since) for m in movement_ids)
        return rows
