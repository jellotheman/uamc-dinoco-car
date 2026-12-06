"""Exercise the retained-matrix runner without ROS, scorers, or bags."""

import json
from pathlib import Path
from shutil import copyfile
import subprocess
import sys

from pytest import fixture, mark


SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
EXPECTED_RECORDS = {
    'basic': [
        's6/live-basic-nominal-r5/nominal/20261204T022534Z-e83ecdea',
        's6/live-basic-variants/blocked/20261204T023008Z-c7048b5d',
        's6/live-basic-variants/prohibited/20261204T022924Z-471233e5',
        's6/live-basic-variants/stale/20261204T023053Z-822d9fb3',
        's6/live-basic-variants/uncertain/20261204T022718Z-82a626a8',
        's6/live-basic-variants/withheld/20261204T022856Z-23cb682f',
        's7/live-basic/nominal/20261204T082351Z-25049ea2',
        's7/live-basic-variants/blocked/20261204T083148Z-a1b8830b',
        's7/live-basic-variants/prohibited/20261204T083118Z-34e38dcc',
        's7/live-basic-variants/stale/20261204T083218Z-f3366eb7',
        's7/live-basic-variants/uncertain/20261204T083006Z-005aec62',
        's7/live-basic-variants/withheld/20261204T083106Z-dff62f14',
    ],
    'qualification': ['s7/live-qualification/nominal/20261204T082449Z-3f5a50a7'],
}
ACTOR_LOGS = ('actor-before.log', 'actor-after.log', 'actor-remove.log', 'actor-confirm-clock.log')
FAKE_SCORER = '''
import json
from pathlib import Path
import sys

record, option, value = sys.argv[1:]
record = Path(record)
if Path(__file__).name == 'score_basic':
    assert option == '--probe'
    probe_path = Path(value)
    trace = json.loads(probe_path.read_text())
    assert Path(trace['record']).resolve() == record.resolve()
    if trace['case'] in {'nominal', 'uncertain', 'prohibited', 'blocked'}:
        for name in ('actor-before.log', 'actor-after.log', 'actor-remove.log', 'actor-confirm-clock.log'):
            assert probe_path.with_name(name).read_text() == name
    report = {'pass': True, 'trace': trace, 'metrics': {'hold_time_s': 2.25, 'flag': True}}
else:
    assert (option, value) == ('--expect', 'completed')
    report = {'geometry_pass': True, 'results': [{'outcome': 1, 'time_s': 17.2}]}
override = record / 'override.json'
print(override.read_text() if override.is_file() else json.dumps(report))
if (record / 'exit').is_file():
    print('fake scorer error', file=sys.stderr)
    sys.exit(7)
'''


def write_json(path, value):
    path.write_text(json.dumps(value), encoding='utf-8')


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


@fixture
def sandbox(tmp_path):
    scripts = tmp_path / 'scripts'
    scripts.mkdir()
    for name in ('scorer_regression', 'scorer_regression_matrix.json'):
        copyfile(SCRIPTS / name, scripts / name)
    for name in ('score_basic', 'score_practice'):
        (scripts / name).write_text(FAKE_SCORER, encoding='utf-8')

    archive = tmp_path / 'original archive'
    baseline = tmp_path / 'baseline.json'
    for kind, entries in EXPECTED_RECORDS.items():
        for entry in entries:
            record = archive / entry
            (record / 'bag').mkdir(parents=True)
            for name in ('session.json', 'bag/metadata.yaml', 'bag/bag_0.mcap'):
                (record / name).touch()
            if kind == 'basic':
                (record / 'capture_end.json').touch()
                case = record.parent.name
                write_json(record.parent / 'check.json', {
                    'case': case, 'record': str(record),
                    'launch': [f'record_root:={record.parent}'],
                })
                if case in ('nominal', 'uncertain', 'prohibited', 'blocked'):
                    for name in ACTOR_LOGS:
                        (record.parent / name).write_text(name, encoding='utf-8')

    def invoke(command='capture', *, root=archive, output=baseline, checkpoint='2a07cd1'):
        args = ['--checkpoint', checkpoint] if command == 'capture' else []
        return subprocess.run(
            [sys.executable, str(scripts / 'scorer_regression'), command,
             '--archive-root', str(root), '--baseline', str(output), *args],
            capture_output=True, text=True,
        )

    return archive, baseline, tmp_path, invoke


def assert_failed(result, text):
    assert result.returncode != 0, result.stdout
    assert text in result.stderr, result.stderr


def test_exact_archived_matrix_and_separate_full_report_compare(sandbox):
    archive, baseline, _, invoke = sandbox
    assert read_json(SCRIPTS / 'scorer_regression_matrix.json') == EXPECTED_RECORDS
    # Nearby recordings must not enter the matrix.
    (archive / Path(EXPECTED_RECORDS['basic'][0]).parent / '20261204T022534Z-other').mkdir()
    capture = invoke()
    assert capture.returncode == 0, capture.stderr
    data = read_json(baseline)
    assert data['checkpoint'] == '2a07cd1'
    assert set(data['scores']) == set(EXPECTED_RECORDS['basic'] + EXPECTED_RECORDS['qualification'])
    before = baseline.read_bytes()
    comparison = invoke('compare')
    assert comparison.returncode == 0, comparison.stderr
    assert '13 cases matched checkpoint 2a07cd1' in comparison.stdout
    assert_failed(invoke(), 'baseline already exists')
    assert baseline.read_bytes() == before


def test_relocated_archive_uses_temporary_probe_and_preserves_original_evidence(sandbox):
    archive, baseline, work_dir, invoke = sandbox
    capture = invoke()
    assert capture.returncode == 0, capture.stderr
    relative = Path(EXPECTED_RECORDS['basic'][0])
    baseline_trace = read_json(baseline)['scores'][relative.as_posix()]['trace']
    assert baseline_trace['record'] == relative.as_posix()
    assert baseline_trace['launch'] == [f'record_root:={archive / relative.parent}']
    relocated = archive.with_name('relocated archive')
    archive.rename(relocated)
    evidence = relocated / relative.parent
    before = {name: (evidence / name).read_bytes() for name in ('check.json', *ACTOR_LOGS)}
    comparison = invoke('compare', root=relocated)
    assert comparison.returncode == 0, comparison.stderr
    assert {name: (evidence / name).read_bytes() for name in before} == before
    assert not list(work_dir.glob('uamc-scorer-regression-*'))


@mark.parametrize('name', ('session.json', 'capture_end.json', 'bag/metadata.yaml', 'bag/bag_0.mcap',
                          '../check.json', '../actor-confirm-clock.log'))
def test_missing_input_fails_without_writing_baseline(sandbox, name):
    archive, baseline, _, invoke = sandbox
    (archive / EXPECTED_RECORDS['basic'][0] / name).unlink()
    assert_failed(invoke(), 'missing required file')
    assert not baseline.exists()


def test_wrong_probe_record_is_rejected_without_rebinding(sandbox):
    archive, baseline, _, invoke = sandbox
    probe = (archive / EXPECTED_RECORDS['basic'][0]).parent / 'check.json'
    data = read_json(probe)
    data['record'] = str(archive / EXPECTED_RECORDS['basic'][1])
    write_json(probe, data)
    assert_failed(invoke(), 'expected an absolute record path ending in')
    assert not baseline.exists()


def test_wrong_scorer_trace_record_is_rejected_before_normalization(sandbox):
    archive, baseline, _, invoke = sandbox
    relative = EXPECTED_RECORDS['basic'][0]
    record = archive / relative
    write_json(record / 'override.json', {
        'pass': True, 'trace': {'record': str(archive.with_name('another archive') / relative)},
    })
    assert_failed(invoke(), 'score trace.record does not identify the selected recording')
    assert not baseline.exists()


def test_redirected_actor_log_is_rejected(sandbox):
    archive, baseline, _, invoke = sandbox
    record = archive / EXPECTED_RECORDS['basic'][0]
    name = ACTOR_LOGS[0]
    log = record.parent / name
    log.unlink()
    log.symlink_to((archive / EXPECTED_RECORDS['basic'][1]).parent / name)
    assert_failed(invoke(), 'not a redirected file')
    assert not baseline.exists()


@mark.parametrize('output', ('not JSON', '{"pass":true} {}', '{"pass":true,"pass":true}',
                             '{"pass":true,"metric":NaN}', '{"pass":true,"metric":1e999}',
                             '{"pass":true,"metric":2.25000000000000001}', '[]'))
def test_invalid_scorer_json_fails_even_with_zero_exit(sandbox, output):
    archive, baseline, _, invoke = sandbox
    (archive / EXPECTED_RECORDS['basic'][0] / 'override.json').write_text(output, encoding='utf-8')
    assert_failed(invoke(), 'JSON')
    assert not baseline.exists()


@mark.parametrize('kind, report, message', (
    ('basic', {'pass': False}, 'requires pass=true'),
    ('basic', {'pass': 1}, 'requires pass=true'),
    ('qualification', {'geometry_pass': False, 'results': [{'outcome': 1}]}, 'requires geometry_pass=true'),
    ('qualification', {'geometry_pass': True, 'results': [{'outcome': True}]}, 'completed outcome'),
    ('qualification', {'geometry_pass': True, 'results': [{'outcome': 1}, {'outcome': 1}]}, 'completed outcome'),
))
def test_nonpassing_verdict_fails_even_with_zero_exit(sandbox, kind, report, message):
    archive, baseline, _, invoke = sandbox
    write_json(archive / EXPECTED_RECORDS[kind][0] / 'override.json', report)
    assert_failed(invoke(), message)
    assert not baseline.exists()


def test_nonzero_scorer_exit_fails_even_with_passing_json(sandbox):
    archive, baseline, _, invoke = sandbox
    (archive / EXPECTED_RECORDS['basic'][0] / 'exit').touch()
    result = invoke()
    assert_failed(result, 'score_basic exited 7')
    assert 'fake scorer error' in result.stderr
    assert not baseline.exists()


@mark.parametrize('changes', ({'hold_time_s': 2.26}, {'flag': 1}, {'added': 'field'}))
def test_compare_rejects_nested_values_type_changes_and_extra_fields(sandbox, changes):
    _, baseline, _, invoke = sandbox
    capture = invoke()
    assert capture.returncode == 0, capture.stderr
    before = read_json(baseline)
    before['scores'][EXPECTED_RECORDS['basic'][0]]['metrics'].update(changes)
    write_json(baseline, before)
    result = invoke('compare')
    assert_failed(result, 'full JSON differs from 2a07cd1')
    assert all(f'"{key}"' in result.stderr for key in changes)


def test_compare_rejects_a_baseline_with_missing_cases(sandbox):
    _, baseline, _, invoke = sandbox
    capture = invoke()
    assert capture.returncode == 0, capture.stderr
    before = read_json(baseline)
    del before['scores'][EXPECTED_RECORDS['qualification'][0]]
    write_json(baseline, before)
    assert_failed(invoke('compare'), 'baseline cases must exactly match')


def test_capture_refuses_to_write_baseline_in_archive(sandbox):
    archive, _, _, invoke = sandbox
    path = archive / 'baseline.json'
    assert_failed(invoke(output=path), 'baseline output must be outside the archive root')
    assert not path.exists()
