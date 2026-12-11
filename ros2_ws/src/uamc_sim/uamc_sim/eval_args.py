"""evaluate_detector's model options from the detector node's parameter file (T8c).

    python3 -m uamc_sim.eval_args detector_params.yaml [DEFAULT_CLASSES]   # one argument per line

so `scripts/dataset.sh evaluate --detector-params FILE` evaluates exactly the model, input size,
strides, blob names and thresholds the `object_detector` node would load from the same file.

    python3 -m uamc_sim.eval_args --observation observation.yaml          # one argument per line

gives `--obs name=value` for every value of the observation node's parameter file, so the range and
light-state steps of the evaluation run with the node's own configuration (stage B review S5).
"""
import sys

import yaml


def detector_args(path, default_classes=None):
    with open(path) as handle:
        document = yaml.safe_load(handle)
    node = next(iter(document.values()))
    p = node['ros__parameters']
    if not p.get('model_param') or not p.get('model_bin'):
        raise ValueError(f'{path}: model_param and model_bin are not set')
    classes = p.get('class_names_file') or default_classes
    if not classes:
        raise ValueError(f'{path}: no class_names_file and no default class list')
    args = ['--param', str(p['model_param']), '--bin', str(p['model_bin']), '--classes', str(classes),
            '--input', f"{p.get('input_width', 416)}x{p.get('input_height', 320)}",
            '--in-name', str(p.get('input_name', 'in0')), '--out-name', str(p.get('output_name', 'out0')),
            '--score', str(p.get('score_threshold', 0.4)), '--nms', str(p.get('nms_threshold', 0.45)),
            '--threads', str(p.get('num_threads', 2))]
    if p.get('strides'):
        args += ['--strides', ','.join(str(v) for v in p['strides'])]
    if p.get('rgb_input'):
        args.append('--rgb')
    for key in ('mean', 'norm'):
        if p.get(key):
            args += [f'--{key}', ','.join(str(v) for v in p[key])]
    return args


def observation_args(path):
    """`--obs name=value` for each scalar parameter of the observation node's file."""
    with open(path) as handle:
        document = yaml.safe_load(handle)
    node = next(iter(document.values()))
    args = []
    for name, value in node['ros__parameters'].items():
        if isinstance(value, (list, dict)) or value is None:
            continue
        args += ['--obs', f'{name}={value}']
    return args


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == '--observation':
        for item in observation_args(argv[1]):
            print(item)
        return
    for item in detector_args(argv[0], argv[1] if len(argv) > 1 else None):
        print(item)


if __name__ == '__main__':
    main()
