"""Light timing: pure schedule and the head bank, no Gazebo."""
import pytest
from uamc_sim.light_schedule import parse_schedule, ScheduleError, SignalBank

CYCLE = {'phases': [{'state': 'red', 'duration_s': 8}, {'state': 'green', 'duration_s': 6},
                    {'state': 'yellow', 'duration_s': 2}]}


@pytest.mark.parametrize('t, state, since', [
    (0.0, 'red', 0.0), (7.99, 'red', 0.0), (8.0, 'green', 8.0), (13.99, 'green', 8.0),
    (14.0, 'yellow', 14.0), (15.99, 'yellow', 14.0), (16.0, 'red', 16.0),
    (25.0, 'green', 24.0), (46.5, 'yellow', 46.0)])
def test_repeating_schedule(t, state, since):
    assert parse_schedule(CYCLE).at(t) == (state, since)


def test_offset_shifts_the_cycle():
    schedule = parse_schedule({**CYCLE, 'offset_s': 8.0})
    assert schedule.at(0.0) == ('green', 0.0 + 8.0 - 8.0)
    assert schedule.at(6.0)[0] == 'yellow'


def test_hold_last_phase_when_not_repeating():
    schedule = parse_schedule({**CYCLE, 'repeat': False})
    assert schedule.at(100.0) == ('yellow', 14.0)
    assert schedule.at(3.0) == ('red', 0.0)


@pytest.mark.parametrize('spec', [
    {'phases': []}, {'phases': [{'state': 'blue', 'duration_s': 1}]},
    {'phases': [{'state': 'red', 'duration_s': 0}]}])
def test_bad_schedules_are_refused(spec):
    with pytest.raises(ScheduleError):
        parse_schedule(spec)


def test_bank_requests_each_change_once_and_reports_applied_state():
    bank = SignalBank({'tl': parse_schedule(CYCLE)}, {'tl': ['m1', 'm2']})
    assert bank.tick(0.0) == [('tl', 'red')]
    assert bank.tick(1.0) == []
    # Nothing is applied until the lamps are confirmed: unknown, not the schedule.
    assert bank.applied() == [('m1', 'tl', None, 0.0), ('m2', 'tl', None, 0.0)]
    bank.confirm('tl', 'red', 0.4)
    assert bank.applied()[0] == ('m1', 'tl', 'red', 0.4)
    assert bank.tick(8.0) == [('tl', 'green')]
    assert bank.applied()[1] == ('m2', 'tl', 'red', 0.4)  # still red on screen
    bank.confirm('tl', 'green', 8.5)
    assert [r[2] for r in bank.applied()] == ['green', 'green']


def test_bank_signals_must_match():
    with pytest.raises(ScheduleError):
        SignalBank({'a': parse_schedule(CYCLE)}, {'b': ['m']})
