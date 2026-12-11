"""The accuracy table is built from evaluate_detector's results file (T8c). Expected numbers are
counted by hand from the rows below."""
import io

import pytest

from uamc_sim import accuracy_table as at

HEADER = ['kind', 'frame', 'split', 'session', 'class', 'band_m', 'true_range_m', 'found', 'iou', 'score',
          'confused_with', 'range_valid', 'range_error_m', 'lamp_true', 'lamp_read', 'view_distance_m']


def obj(cls, band, found, range_error=None, lamp_true='', lamp_read='', confused=''):
    return ['object', 'f', 'holdout', 's', cls, str(band), str(band), '1' if found else '0', '0.8', '0.9',
            confused, '1' if range_error is not None else '0',
            '' if range_error is None else str(range_error), lamp_true, lamp_read, '']


def fp(cls, band):
    return ['false_positive', 'f', 'holdout', 's', cls, str(band), '', '0', '', '0.6', '', '', '', '', '', '1.0']


def rows_text(rows):
    return '\n'.join('\t'.join(r) for r in [HEADER] + rows) + '\n'


ROWS = [
    obj('stop', 1.0, True, 0.02), obj('stop', 1.0, True, -0.04), obj('stop', 1.0, True, 0.0),
    obj('stop', 1.0, False, confused='parking'),
    obj('stop', 0.5, True, 0.01), obj('stop', 2.0, False),
    fp('stop', 1.0),
    obj('traffic_light', 1.0, True, 0.0, 'red', 'red'), obj('traffic_light', 1.0, True, 0.0, 'green', 'green'),
    obj('traffic_light', 1.0, True, 0.0, 'green', 'green'), obj('traffic_light', 1.0, True, 0.0, 'red', 'unknown'),
    obj('traffic_light', 1.0, False, lamp_true='green'),
]


def test_recall_per_class_and_band_counts_found_over_labelled():
    summary = at.summarise(io.StringIO(rows_text(ROWS)))
    stop = summary['classes']['stop']
    assert stop['bands'][1.0]['n'] == 4 and stop['bands'][1.0]['found'] == 3
    assert stop['bands'][1.0]['recall'] == pytest.approx(0.75)
    assert stop['bands'][0.5]['recall'] == pytest.approx(1.0)
    assert stop['bands'][2.0]['recall'] == pytest.approx(0.0)
    assert stop['bands'][1.5]['n'] == 0 and stop['bands'][1.5]['recall'] is None
    # Pooled over 0.5 to 1.5 m: 4 found of 5.
    assert stop['near_recall'] == pytest.approx(4 / 5)


def test_precision_counts_false_positives_against_the_found_objects():
    stop = at.summarise(io.StringIO(rows_text(ROWS)))['classes']['stop']
    assert stop['bands'][1.0]['false_positives'] == 1
    assert stop['bands'][1.0]['precision'] == pytest.approx(3 / 4)       # 3 true positives, 1 false
    assert stop['precision'] == pytest.approx(4 / 5)                      # all bands: 4 TP, 1 FP
    assert stop['bands'][0.5]['precision'] == pytest.approx(1.0)


def test_range_error_is_the_mean_and_mean_absolute_error_of_found_objects():
    cell = at.summarise(io.StringIO(rows_text(ROWS)))['classes']['stop']['bands'][1.0]['range']
    assert cell['n'] == 3
    assert cell['mean'] == pytest.approx((0.02 - 0.04 + 0.0) / 3)
    assert cell['mae'] == pytest.approx((0.02 + 0.04 + 0.0) / 3)


def test_light_state_is_counted_over_found_housings_and_over_all_housings():
    light = at.summarise(io.StringIO(rows_text(ROWS)))['light']
    cell = light['bands'][1.0]
    assert cell['found'] == 4 and cell['correct'] == 3 and cell['unknown'] == 1 and cell['wrong'] == 0
    assert cell['accuracy_of_found'] == pytest.approx(3 / 4)
    assert cell['accuracy_of_all'] == pytest.approx(3 / 5)   # the missed housing counts against it
    assert light['accuracy_of_found'] == pytest.approx(3 / 4)


def test_targets_are_judged_from_the_counts_and_stated_either_way():
    summary = at.summarise(io.StringIO(rows_text(ROWS)))
    targets = summary['targets']
    assert targets['signs']['stop']['near_recall'] == pytest.approx(0.8)
    assert targets['signs']['stop']['met'] is False
    assert targets['light']['met'] is False and targets['all_met'] is False
    perfect = [obj('stop', 1.0, True, 0.0)] * 10 + [obj('traffic_light', 1.0, True, 0.0, 'red', 'red')] * 20
    assert at.summarise(io.StringIO(rows_text(perfect)))['targets']['all_met'] is True


def test_markdown_states_the_numbers_and_the_verdict_plainly():
    text = at.render_markdown(at.summarise(io.StringIO(rows_text(ROWS))), title='Smoke', notes=['a note'])
    assert text.startswith('# Smoke')
    assert 'a note' in text
    assert '| stop |' in text and '75%' in text            # recall at 1.0 m
    assert 'NOT MET' in text
    assert 'traffic_light' in text


def test_a_results_file_with_other_columns_is_refused():
    with pytest.raises(ValueError, match='columns'):
        at.summarise(io.StringIO('a\tb\n1\t2\n'))


def test_classes_with_no_labelled_object_are_counted_once_not_given_rows():
    rows = ROWS + [fp('airplane', 1.0), fp('airplane', 1.5), fp('kite', 0.5)]
    text = at.render_markdown(at.summarise(io.StringIO(rows_text(rows))))
    assert '| airplane |' not in text and '| kite |' not in text
    assert 'airplane 2, kite 1' in text


def test_oracle_tables_do_not_pass_or_fail_detection():
    perfect = [obj('stop', 1.0, True, 0.0)] * 10 + [obj('traffic_light', 1.0, True, 0.0, 'red', 'red')] * 20
    text = at.render_markdown(at.summarise(io.StringIO(rows_text(perfect))), oracle=True)
    assert 'found by construction' in text
    assert 'all targets met' not in text and '| stop found' not in text
    assert 'Light state: met' in text
