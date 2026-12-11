"""The offline accuracy table (T8c): `evaluate_detector`'s results file in, markdown out.

Per class and distance band (0.5, 1.0, 1.5, 2.0 m, the object's true range from the rear axle):
recall (found over labelled), precision (false positives are binned by the distance the frame was
set up for), range error of found objects (estimated minus true, the observation node's known-size
range), and light-state accuracy of the signal head (the T8b light reader, over found housings and
over all housings). The plan's provisional hold-out targets are stated against the counts either
way: every sign class found in at least 90 % of the objects at 0.5 to 1.5 m, light state correct in
at least 95 %. Nothing here tunes anything; it counts.

    python3 -m uamc_sim.accuracy_table results.tsv [--title T] [--note TEXT]... > table.md
"""
from argparse import ArgumentParser
import csv
import statistics
import sys

BANDS = (0.5, 1.0, 1.5, 2.0)
NEAR_BANDS = (0.5, 1.0, 1.5)
NOT_SIGNS = {'traffic_light', 'pedestrian', 'obstacle_car'}
SIGN_TARGET = 0.90
LIGHT_TARGET = 0.95
COLUMNS = ['kind', 'frame', 'split', 'session', 'class', 'band_m', 'true_range_m', 'found', 'iou', 'score',
           'confused_with', 'range_valid', 'range_error_m', 'lamp_true', 'lamp_read', 'view_distance_m']


def _ratio(a, b):
    return a / b if b else None


def _band(text):
    value = float(text) if text else -1.0
    return next((b for b in BANDS if abs(b - value) < 1e-6), None)


def _range_cell(errors):
    if not errors:
        return {'n': 0, 'mean': None, 'mae': None}
    return {'n': len(errors), 'mean': statistics.fmean(errors),
            'mae': statistics.fmean(abs(e) for e in errors)}


def summarise(handle):
    reader = csv.reader(handle, delimiter='\t')
    header = next(reader, None)
    if header != COLUMNS:
        raise ValueError(f'results file has the wrong columns: {header}')
    objects, positives = [], []
    for row in reader:
        record = dict(zip(COLUMNS, row))
        (objects if record['kind'] == 'object' else positives).append(record)

    classes = {}
    names = sorted({r['class'] for r in objects} | {r['class'] for r in positives})
    for name in names:
        bands = {}
        for band in BANDS:
            mine = [r for r in objects if r['class'] == name and _band(r['band_m']) == band]
            found = [r for r in mine if r['found'] == '1']
            false = [r for r in positives if r['class'] == name and _band(r['band_m']) == band]
            errors = [float(r['range_error_m']) for r in found if r['range_valid'] == '1']
            bands[band] = {'n': len(mine), 'found': len(found), 'recall': _ratio(len(found), len(mine)),
                           'false_positives': len(false),
                           'precision': _ratio(len(found), len(found) + len(false)),
                           'range': _range_cell(errors)}
        all_objects = [r for r in objects if r['class'] == name]
        found_all = [r for r in all_objects if r['found'] == '1']
        false_all = [r for r in positives if r['class'] == name]
        near = [r for r in all_objects if _band(r['band_m']) in NEAR_BANDS]
        near_found = [r for r in near if r['found'] == '1']
        classes[name] = {
            'bands': bands, 'n': len(all_objects), 'found': len(found_all),
            'false_positives': len(false_all),
            'precision': _ratio(len(found_all), len(found_all) + len(false_all)),
            'near_n': len(near), 'near_found': len(near_found), 'near_recall': _ratio(len(near_found), len(near)),
            'confusions': sorted({r['confused_with'] for r in all_objects if r['confused_with']})}

    light_bands = {}
    for band in BANDS:
        heads = [r for r in objects if r['class'] == 'traffic_light' and _band(r['band_m']) == band
                 and r['lamp_true']]
        found = [r for r in heads if r['found'] == '1']
        correct = sum(1 for r in found if r['lamp_read'] == r['lamp_true'])
        unknown = sum(1 for r in found if r['lamp_read'] in ('unknown', ''))
        light_bands[band] = {
            'n': len(heads), 'found': len(found), 'correct': correct, 'unknown': unknown,
            'wrong': len(found) - correct - unknown, 'accuracy_of_found': _ratio(correct, len(found)),
            'accuracy_of_all': _ratio(correct, len(heads))}
    heads = [r for r in objects if r['class'] == 'traffic_light' and r['lamp_true']]
    found = [r for r in heads if r['found'] == '1']
    correct = sum(1 for r in found if r['lamp_read'] == r['lamp_true'])
    light = {'bands': light_bands, 'n': len(heads), 'found': len(found), 'correct': correct,
             'accuracy_of_found': _ratio(correct, len(found)), 'accuracy_of_all': _ratio(correct, len(heads))}

    sign_names = [n for n in classes if n not in NOT_SIGNS and classes[n]['near_n']]
    signs = {n: {'near_recall': classes[n]['near_recall'], 'near_n': classes[n]['near_n'],
                 'met': classes[n]['near_recall'] >= SIGN_TARGET} for n in sign_names}
    light_met = light['accuracy_of_found'] is not None and light['accuracy_of_found'] >= LIGHT_TARGET
    targets = {'signs': signs, 'light': {'accuracy': light['accuracy_of_found'], 'n': light['found'],
                                         'met': light_met},
               'all_met': bool(signs) and all(s['met'] for s in signs.values()) and light_met}
    return {'classes': classes, 'light': light, 'targets': targets,
            'frames': len({r['frame'] for r in objects} | {r['frame'] for r in positives})}


def _pct(value):
    return '-' if value is None else f'{100 * value:.0f}%'


def _cm(value):
    return '-' if value is None else f'{100 * value:+.1f}'


def render_markdown(summary, title='Accuracy', notes=(), oracle=False):
    out = [f'# {title}', '']
    for note in notes:
        out += [note, '']
    out += ['Distance bands are the object\'s true range from the rear axle, within 0.25 m of the band '
            'centre; a found object is a same-class detection with IoU of at least the threshold.', '']
    labelled = {name: c for name, c in summary['classes'].items() if c['n']}
    stray = {name: c['false_positives'] for name, c in summary['classes'].items()
             if not c['n'] and c['false_positives']}
    out += ['## Recall and precision by class and distance', '',
            '| class | n | ' + ' | '.join(f'recall {b} m (n)' for b in BANDS) + ' | recall 0.5-1.5 m | precision |',
            '| --- | ---: | ' + ' | '.join('---:' for _ in BANDS) + ' | ---: | ---: |']
    for name, c in labelled.items():
        cells = ' | '.join(f"{_pct(c['bands'][b]['recall'])} ({c['bands'][b]['n']})" for b in BANDS)
        out.append(f"| {name} | {c['n']} | {cells} | {_pct(c['near_recall'])} | {_pct(c['precision'])} |")
    out += ['', 'Precision is found objects over found objects plus false positives, all bands. '
            'False positives per band: ' + ', '.join(
                f"{name} " + '/'.join(str(c['bands'][b]['false_positives']) for b in BANDS)
                for name, c in labelled.items()) + f' (bands {"/".join(str(b) for b in BANDS)} m).', '']
    if stray:
        out += ['Detections of classes with no labelled object here (a model with other classes, such as COCO): '
                'wrong by definition and not scored per class: ' +
                ', '.join(f'{name} {count}' for name, count in sorted(stray.items())) + '.', '']
    confused = {n: c['confusions'] for n, c in labelled.items() if c['confusions']}
    if confused:
        out += ['Missed objects that overlapped a different class: ' + '; '.join(
            f'{n} as {", ".join(v)}' for n, v in confused.items()) + '.', '']
    out += ['## Range error of found objects (estimated minus true, cm: mean / mean absolute, n)', '',
            '| class | ' + ' | '.join(f'{b} m' for b in BANDS) + ' |', '| --- | ' + ' | '.join('---:' for _ in BANDS) + ' |']
    for name, c in labelled.items():
        cells = []
        for b in BANDS:
            r = c['bands'][b]['range']
            cells.append('-' if not r['n'] else f"{_cm(r['mean'])} / {100 * r['mae']:.1f} ({r['n']})")
        out.append(f'| {name} | ' + ' | '.join(cells) + ' |')
    out += ['', '## Light state (traffic_light, by brightness and hue in the detected housing)', '',
            '| band | housings | found | correct | unknown | wrong | accuracy of found | accuracy of all |',
            '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    light = summary['light']
    for b in BANDS:
        c = light['bands'][b]
        out.append(f"| {b} m | {c['n']} | {c['found']} | {c['correct']} | {c['unknown']} | {c['wrong']} | "
                   f"{_pct(c['accuracy_of_found'])} | {_pct(c['accuracy_of_all'])} |")
    out.append(f"| all | {light['n']} | {light['found']} | {light['correct']} | | | "
               f"{_pct(light['accuracy_of_found'])} | {_pct(light['accuracy_of_all'])} |")
    targets = summary['targets']
    out += ['', '## Provisional hold-out targets (plan T8)', '',
            f'Every sign class found in at least {100 * SIGN_TARGET:.0f}% of its objects at 0.5-1.5 m, and '
            f'light state correct in at least {100 * LIGHT_TARGET:.0f}% of found housings.', '']
    if oracle:
        out += ['The boxes are the labels, so every object is found by construction and detection cannot be judged '
                'here; only the light-state target below is measured, and only for the housings that were '
                'labelled.', '']
    out += ['| target | result | verdict |', '| --- | ---: | --- |']
    if not oracle:
        for name, s_ in targets['signs'].items():
            out.append(f"| {name} found at 0.5-1.5 m | {_pct(s_['near_recall'])} of {s_['near_n']} | "
                       f"{'met' if s_['met'] else 'NOT MET'} |")
        if not targets['signs']:
            out.append('| sign classes | none labelled at 0.5-1.5 m | NOT MET |')
    out.append(f"| light state | {_pct(targets['light']['accuracy'])} of {targets['light']['n']} | "
               f"{'met' if targets['light']['met'] else 'NOT MET'} |")
    if oracle:
        out += ['', f"Light state: {'met' if targets['light']['met'] else 'NOT MET'} (detection not judged).", '']
    else:
        out += ['', f"Overall: {'all targets met' if targets['all_met'] else 'targets NOT MET'}.", '']
    return '\n'.join(out)


def main(argv=None):
    parser = ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('results', type=open)
    parser.add_argument('--title', default='Offline accuracy')
    parser.add_argument('--note', action='append', default=[])
    parser.add_argument('--oracle', action='store_true',
                        help='the detections were the labelled boxes: do not judge detection')
    args = parser.parse_args(argv)
    sys.stdout.write(render_markdown(summarise(args.results), args.title, args.note, args.oracle))


if __name__ == '__main__':
    main()
