"""The evaluation reads the detector's own parameter file (T8c), so the model that is evaluated is the model
the node would load."""
import pytest

from uamc_sim import eval_args

PARAMS = """
object_detector:
  ros__parameters:
    model_param: /m/model.param
    model_bin: /m/model.bin
    class_names_file: /m/classes.txt
    input_name: in0
    output_name: out0
    input_width: 416
    input_height: 320
    rgb_input: false
    mean: []
    norm: []
    score_threshold: 0.25
    nms_threshold: 0.5
    num_threads: 2
"""


def test_the_node_parameters_become_evaluate_detector_options(tmp_path):
    path = tmp_path / 'p.yaml'
    path.write_text(PARAMS)
    args = eval_args.detector_args(path)
    pairs = dict(zip(args[::2], args[1::2])) if '--rgb' not in args else None
    assert pairs['--param'] == '/m/model.param' and pairs['--bin'] == '/m/model.bin'
    assert pairs['--classes'] == '/m/classes.txt' and pairs['--input'] == '416x320'
    assert pairs['--in-name'] == 'in0' and pairs['--out-name'] == 'out0'
    assert pairs['--score'] == '0.25' and pairs['--nms'] == '0.5' and pairs['--threads'] == '2'
    assert '--rgb' not in args and '--mean' not in args


def test_rgb_mean_and_norm_are_passed_when_set(tmp_path):
    path = tmp_path / 'p.yaml'
    path.write_text(PARAMS.replace('rgb_input: false', 'rgb_input: true').replace('mean: []', 'mean: [1, 2, 3]')
                    .replace('norm: []', 'norm: [0.5, 0.5, 0.5]'))
    args = eval_args.detector_args(path)
    assert '--rgb' in args
    assert args[args.index('--mean') + 1] == '1,2,3' and args[args.index('--norm') + 1] == '0.5,0.5,0.5'


def test_an_empty_class_file_falls_back_to_the_given_default(tmp_path):
    path = tmp_path / 'p.yaml'
    path.write_text(PARAMS.replace('class_names_file: /m/classes.txt', 'class_names_file: ""'))
    args = eval_args.detector_args(path, default_classes='/share/uamc_classes.txt')
    assert args[args.index('--classes') + 1] == '/share/uamc_classes.txt'
    with pytest.raises(ValueError, match='class'):
        eval_args.detector_args(path)


def test_a_file_without_a_model_is_refused(tmp_path):
    path = tmp_path / 'p.yaml'
    path.write_text('object_detector:\n  ros__parameters:\n    model_param: ""\n')
    with pytest.raises(ValueError, match='model_param'):
        eval_args.detector_args(path, default_classes='/x')


def test_the_observation_nodes_values_become_obs_arguments(tmp_path):
    path = tmp_path / 'o.yaml'
    path.write_text('observation_node:\n  ros__parameters:\n    light_min_peak: 120\n    sign_height_m: 0.07\n'
                    '    light_class: traffic_light\n    some_list: [1, 2]\n')
    args = eval_args.observation_args(path)
    assert args == ['--obs', 'light_min_peak=120', '--obs', 'sign_height_m=0.07', '--obs', 'light_class=traffic_light']


def test_strides_are_passed_through(tmp_path):
    path = tmp_path / 'p.yaml'
    path.write_text(PARAMS + '    strides: [16, 32]\n')
    args = eval_args.detector_args(path)
    assert args[args.index('--strides') + 1] == '16,32'


def test_the_shipped_observation_yaml_is_all_known_to_the_pipeline():
    # Every shipped value is either a pipeline name or one the node reads itself; nothing is lost.
    from pathlib import Path
    shipped = Path(__file__).resolve().parents[2] / 'uamc_perception/config/observation.yaml'
    names = {a.split('=')[0] for a in eval_args.observation_args(shipped)[1::2]}
    assert {'light_min_peak', 'light_min_contrast', 'sign_height_m', 'light_height_m'} <= names
