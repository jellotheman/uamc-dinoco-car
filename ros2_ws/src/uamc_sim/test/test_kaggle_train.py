"""The Kaggle training route (T8e), with the kaggle CLI replaced by a recording fake.

Nothing here needs a network, a GPU, torch or a Kaggle account. The recipe's commands are checked
with a fake runner that creates the files each command would have made."""
import ast
import json
import os
from pathlib import Path
import zipfile

import numpy as np
import pytest

from uamc_sim import dataset_check, detector_recipe, kaggle_train, ncnn_focus_patch
from uamc_sim.dataset_labels import Label
from uamc_sim.dataset_writer import DatasetWriter

CLASSES = ['stop', 'parking', 'priority', 'crosswalk', 'highway_entrance', 'highway_exit',
           'roundabout', 'one_way', 'no_entry', 'traffic_light', 'pedestrian', 'obstacle_car']
PNNX_PARAM = """7767517
299 339
Input                    in0                      0 1 in0
Split                    splitncnn_0              1 4 in0 1 2 3 4
Tensor.slice             Tensor.slice_23          1 1 4 5
Tensor.slice             Tensor.slice_25          1 1 3 6
Tensor.slice             Tensor.slice_27          1 1 2 7
Tensor.slice             Tensor.slice_29          1 1 1 8
Concat                   cat_0                    4 1 5 7 6 8 9 0=0
Convolution              conv_115                 1 1 9 10 0=16 1=3 11=3 12=1 13=1 14=1 2=1 3=1 4=1 5=1 6=1728
"""


def make_dataset(root):
    writer = DatasetWriter(root, CLASSES, 640, 480)
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    for number, (session, split) in enumerate({'s00': 'train', 's01': 'val', 's02': 'holdout'}.items()):
        labels = [Label('s', 'stop', (100.0, 100.0, 140.0, 130.0), 1.0, 0.0, 1.0)]
        writer.add_frame(split, session, f'{session}_00000', image, labels, 1.0)
    writer.finish({'fx': 1}, {})
    return Path(root)


class FakeKaggle:
    """Records every CLI call; `answers` maps a command prefix to (code, text) or a callable."""

    def __init__(self, output_zip=None, kernel_states=('running', 'complete'), dataset_exists=False):
        self.calls = []
        self.output_zip = output_zip
        self.kernel_states = list(kernel_states)
        self.dataset_exists = dataset_exists

    def __call__(self, args, cwd=None):
        self.calls.append(list(args))
        head = args[:2]
        if head == ['config', 'view']:
            return 0, 'username: tester\n'
        if head == ['datasets', 'create']:
            if self.dataset_exists:
                return 1, 'Dataset slug already in use'
            self.dataset_exists = True
            return 0, 'Your private Dataset is being created.'
        if head == ['datasets', 'version']:
            return 0, 'Dataset version is being created.'
        if head == ['datasets', 'status']:
            return (0, 'ready') if self.dataset_exists else (1, '404 Not Found')
        if head == ['kernels', 'push']:
            return 0, 'Kernel version 1 successfully pushed.'
        if head == ['kernels', 'status']:
            state = self.kernel_states.pop(0) if len(self.kernel_states) > 1 else self.kernel_states[0]
            return 0, f'tester/k has status "KernelWorkerStatus.{state.upper()}"'
        if head == ['kernels', 'output']:
            out = Path(args[args.index('-p') + 1])
            out.mkdir(parents=True, exist_ok=True)
            (out / 'k.log').write_text('log line 1\nlog line 2\n')
            if self.output_zip and 'complete' in self.kernel_states[-1]:
                (out / (detector_recipe.PACKAGE_NAME + '.zip')).write_bytes(Path(self.output_zip).read_bytes())
            return 0, 'Output file downloaded'
        raise AssertionError(f'unexpected kaggle call {args}')

    def verbs(self):
        return [' '.join(c[:2]) for c in self.calls]


def kernel_zip(tmp_path, param=PNNX_PARAM.replace('Tensor.slice', 'Reshape'), classes=CLASSES):
    """A zip as the kernel writes it."""
    folder = tmp_path / 'kernel_out'
    folder.mkdir(exist_ok=True)
    classes_file = folder / 'classes.txt'
    classes_file.write_text('\n'.join(classes) + '\n')
    pkg = folder / 'pkg'
    pkg.mkdir(exist_ok=True)
    (pkg / 'model.param').write_text(param)
    (pkg / 'model.bin').write_bytes(b'\x00' * 16)
    return detector_recipe.package(str(pkg), str(classes_file), {'epochs': 1})


# --- credential ------------------------------------------------------------------------------

def test_credential_present_only_looks_at_existence(tmp_path):
    assert not kaggle_train.credential_present({}, tmp_path)
    assert kaggle_train.credential_present({'KAGGLE_API_TOKEN': 'x'}, tmp_path)
    (tmp_path / '.kaggle').mkdir()
    (tmp_path / '.kaggle' / 'access_token').write_text('not-a-real-token')
    assert kaggle_train.credential_present({}, tmp_path)


def test_no_credential_stops_with_the_setup_steps_and_makes_no_cli_call(tmp_path, capsys):
    fake = FakeKaggle()
    said = []
    code = kaggle_train.run([str(make_dataset(tmp_path / 'ds')), '--work-dir', str(tmp_path / 'w')],
                            cli=fake, say=said.append, environ={}, home=tmp_path)
    assert code == 3 and fake.calls == []
    assert 'access_token' in said[0] and 'phone' in said[0]


# --- packaging and metadata -------------------------------------------------------------------

def test_dataset_zip_is_identical_for_identical_content_and_leaves_out_eval_folders(tmp_path):
    root = make_dataset(tmp_path / 'ds')
    (root / 'eval-model-holdout').mkdir()
    (root / 'eval-model-holdout' / 'table.md').write_text('old results')
    first, sha1 = kaggle_train.package_dataset(root, tmp_path / 'a')
    second, sha2 = kaggle_train.package_dataset(root, tmp_path / 'b')
    assert sha1 == sha2
    names = zipfile.ZipFile(first).namelist()
    assert 'classes.txt' in names and 'annotations/instances_train.json' in names
    assert not any(n.startswith('eval-') for n in names)
    (root / 'objects.tsv').write_text('changed')
    assert kaggle_train.package_dataset(root, tmp_path / 'c')[1] != sha1


def test_package_refuses_a_directory_that_is_not_a_dataset(tmp_path):
    (tmp_path / 'empty').mkdir()
    with pytest.raises(kaggle_train.TrainError, match='not a generated dataset'):
        kaggle_train.package_dataset(tmp_path / 'empty', tmp_path / 'out')


def test_kernel_metadata_is_private_gpu_with_internet_and_the_dataset():
    meta = kaggle_train.kernel_metadata('tester', 'uamc-yolox-nano-abc', 'tester/uamc-detector-dataset')
    assert meta['id'] == 'tester/uamc-yolox-nano-abc' and meta['title'] == 'uamc-yolox-nano-abc'
    assert meta['is_private'] is True and meta['enable_gpu'] is True and meta['enable_internet'] is True
    assert meta['dataset_sources'] == ['tester/uamc-detector-dataset']
    assert meta['kernel_type'] == 'script' and meta['code_file'] == 'train.py'
    assert 'licenses' in kaggle_train.dataset_metadata('tester')


def test_kernel_script_is_valid_python_and_embeds_the_one_recipe_verbatim():
    script = kaggle_train.kernel_script_source(kaggle_train.run_settings(5, 16))
    ast.parse(script)
    for module in (dataset_check, ncnn_focus_patch, detector_recipe):
        assert Path(module.__file__).read_text() in script
    assert "'epochs': 5" in script and "'batch_size': 16" in script
    assert 'ultralytics' not in script.lower().replace('# generated', '')


def test_the_notebook_embeds_the_same_recipe_text():
    notebook = json.loads((Path(__file__).resolve().parents[1] / 'training' / 'uamc_yolox_nano.ipynb').read_text())
    cells = [''.join(cell['source']) for cell in notebook['cells']]
    assert any(Path(detector_recipe.__file__).read_text().strip('\n') in cell for cell in cells)


def test_kernel_name_follows_dataset_and_script():
    one = kaggle_train.kernel_slug('a' * 64, 'script')
    assert one == kaggle_train.kernel_slug('a' * 64, 'script')
    assert one != kaggle_train.kernel_slug('b' * 64, 'script') != kaggle_train.kernel_slug('a' * 64, 'other')
    assert one.startswith('uamc-yolox-nano-')


# --- status -----------------------------------------------------------------------------------

@pytest.mark.parametrize('text, state', [
    ('tester/k has status "KernelWorkerStatus.COMPLETE"', 'complete'),
    ('tester/k has status "COMPLETE"', 'complete'),
    ('has status "KernelWorkerStatus.RUNNING"', 'running'),
    ('has status "KernelWorkerStatus.QUEUED"', 'queued'),
    ('has status "KernelWorkerStatus.ERROR"', 'error'),
    ('has status "KernelWorkerStatus.CANCEL_ACKNOWLEDGED"', 'cancelled'),
    ('something else', 'unknown')])
def test_status_parsing(text, state):
    assert kaggle_train.parse_status(text) == state


def test_polling_sleeps_between_calls_and_stops_at_the_final_state():
    fake = FakeKaggle(kernel_states=('queued', 'running', 'running', 'complete'))
    sleeps = []
    state = kaggle_train.wait_for_kernel(fake, 'tester/k', poll_seconds=77, sleep=sleeps.append, say=lambda *_: None)
    assert state == 'complete' and sleeps == [77, 77, 77]


def test_polling_gives_up_after_the_limit_and_says_how_to_re_attach():
    fake = FakeKaggle(kernel_states=('running',))
    now = [0]

    def sleep(seconds):
        now[0] += seconds
    with pytest.raises(kaggle_train.TrainError, match='re-attach'):
        kaggle_train.wait_for_kernel(fake, 'tester/k', poll_seconds=60, max_seconds=300, sleep=sleep,
                                     clock=lambda: now[0], say=lambda *_: None)


# --- output ------------------------------------------------------------------------------------

def test_unpack_fills_in_the_paths_and_keeps_the_class_list(tmp_path):
    out = tmp_path / 'out'
    out.mkdir()
    (out / 'uamc_detector_ncnn.zip').write_bytes(Path(kernel_zip(tmp_path)).read_bytes())
    params = kaggle_train.unpack_output(out, tmp_path / 'models')
    text = params.read_text()
    assert '/ABSOLUTE/PATH' not in text and str((tmp_path / 'models').resolve()) + '/model.param' in text
    for name in ('model.param', 'model.bin', 'uamc_classes.txt', 'detector_params.yaml'):
        assert (tmp_path / 'models' / name).is_file()
    dataset = make_dataset(tmp_path / 'ds')
    kaggle_train.class_check(tmp_path / 'models', dataset)
    (tmp_path / 'models' / 'uamc_classes.txt').write_text('stop\nparking\n')
    with pytest.raises(kaggle_train.TrainError, match='class list'):
        kaggle_train.class_check(tmp_path / 'models', dataset)


def test_unpack_refuses_a_model_with_the_unpatched_stem(tmp_path):
    out = tmp_path / 'out'
    out.mkdir()
    (out / 'uamc_detector_ncnn.zip').write_bytes(Path(kernel_zip(tmp_path, param=PNNX_PARAM)).read_bytes())
    with pytest.raises(kaggle_train.TrainError, match='Tensor.slice'):
        kaggle_train.unpack_output(out, tmp_path / 'models')


def test_unpack_names_what_is_missing(tmp_path):
    (tmp_path / 'out').mkdir()
    with pytest.raises(kaggle_train.TrainError, match='neither'):
        kaggle_train.unpack_output(tmp_path / 'out', tmp_path / 'models')


# --- the whole host flow ---------------------------------------------------------------------------

def host_run(tmp_path, fake, *extra):
    said = []
    code = kaggle_train.run([str(tmp_path / 'ds'), '--work-dir', str(tmp_path / 'w'), '--models-dir',
                             str(tmp_path / 'models'), '--poll-seconds', '1', *extra],
                            cli=fake, say=said.append, sleep=lambda s: None, environ={'KAGGLE_API_TOKEN': 'x'})
    return code, said


def test_full_flow_uploads_pushes_polls_downloads_and_unpacks(tmp_path):
    make_dataset(tmp_path / 'ds')
    fake = FakeKaggle(output_zip=kernel_zip(tmp_path))
    code, said = host_run(tmp_path, fake)
    assert code == 0
    assert fake.verbs() == ['config view', 'datasets status', 'datasets create', 'datasets status', 'kernels push',
                            'kernels status', 'kernels status', 'kernels output']
    assert (tmp_path / 'models' / 'model.param').is_file()
    assert any(line.startswith('DETECTOR_PARAMS=') for line in said)
    push = next(c for c in fake.calls if c[:2] == ['kernels', 'push'])
    kernel_dir = Path(push[push.index('-p') + 1])
    assert json.loads((kernel_dir / 'kernel-metadata.json').read_text())['is_private'] is True
    assert (kernel_dir / 'train.py').is_file()


def test_a_rerun_with_nothing_changed_uploads_and_trains_nothing(tmp_path):
    make_dataset(tmp_path / 'ds')
    host_run(tmp_path, FakeKaggle(output_zip=kernel_zip(tmp_path)))
    again = FakeKaggle(output_zip=kernel_zip(tmp_path))
    assert host_run(tmp_path, again)[0] == 0
    assert again.verbs() == ['config view']


def test_changed_dataset_adds_a_version_and_trains_again(tmp_path):
    root = make_dataset(tmp_path / 'ds')
    host_run(tmp_path, FakeKaggle(output_zip=kernel_zip(tmp_path)))
    (root / 'objects.tsv').write_text('changed')
    again = FakeKaggle(output_zip=kernel_zip(tmp_path), dataset_exists=True)
    assert host_run(tmp_path, again)[0] == 0
    assert again.verbs()[:4] == ['config view', 'datasets status', 'datasets version', 'datasets status']
    assert 'kernels push' in again.verbs()


def test_a_run_cut_off_while_the_kernel_runs_re_attaches_without_pushing(tmp_path):
    make_dataset(tmp_path / 'ds')
    stopped = FakeKaggle(kernel_states=('running',))
    with pytest.raises(kaggle_train.TrainError):
        host_run(tmp_path, stopped, '--max-hours', '0.0001')
    resumed = FakeKaggle(output_zip=kernel_zip(tmp_path), kernel_states=('running', 'complete'))
    assert host_run(tmp_path, resumed)[0] == 0
    assert 'kernels push' not in resumed.verbs() and 'datasets create' not in resumed.verbs()


def test_a_failed_kernel_reports_its_log_and_the_next_run_pushes_again(tmp_path):
    make_dataset(tmp_path / 'ds')
    failing = FakeKaggle(kernel_states=('error',))
    with pytest.raises(kaggle_train.TrainError, match='log line 2'):
        host_run(tmp_path, failing)
    again = FakeKaggle(output_zip=kernel_zip(tmp_path))
    assert host_run(tmp_path, again)[0] == 0
    assert 'kernels push' in again.verbs()


def test_dry_run_prints_the_plan_and_touches_nothing(tmp_path):
    fake = FakeKaggle()
    said = []
    code = kaggle_train.run([str(tmp_path / 'ds'), '--dry-run', '--work-dir', str(tmp_path / 'w')], cli=fake,
                            say=said.append, environ={}, home=tmp_path)
    assert code == 0 and fake.calls == [] and not (tmp_path / 'w').exists()
    assert 'private' in said[0] and 'MISSING' in said[1]


# --- the recipe's commands (fake runner) ----------------------------------------------------------------

class FakeRecipeRun:
    """Creates what each command would have made and records the commands."""

    def __init__(self):
        self.commands = []

    def __call__(self, command, cwd=None, log=None):
        command = [str(c) for c in command]
        self.commands.append(command)
        if command[0] == 'git':
            (Path(command[-1]) / 'yolox').mkdir(parents=True)
            (Path(command[-1]) / 'requirements.txt').write_text('numpy\n')
        elif command[0] == 'curl':
            Path(command[command.index('-o') + 1]).write_bytes(b'weights')
        elif command[1:2] == ['tools/train.py']:
            ckpt = Path(cwd) / 'YOLOX_outputs' / detector_recipe.EXP_NAME
            ckpt.mkdir(parents=True)
            (ckpt / 'latest_ckpt.pth').write_bytes(b'ckpt')
            if log:
                Path(log).write_text('epoch log\n')
        elif command[1].endswith('uamc_export_onnx.py'):
            Path(command[-1]).write_bytes(b'onnx')
        elif command[0].endswith('pnnx'):
            (Path(cwd) / 'uamc.ncnn.param').write_text(PNNX_PARAM)
            (Path(cwd) / 'uamc.pnnx.param').write_text('pnnx param')
            (Path(cwd) / 'uamc.ncnn.bin').write_bytes(b'bin')


@pytest.fixture
def fake_pnnx(tmp_path, monkeypatch):
    binary = tmp_path / 'bin' / 'pnnx'
    binary.parent.mkdir()
    binary.write_text('#!/bin/sh\n')
    monkeypatch.setattr(detector_recipe, 'find_pnnx', lambda: str(binary))


def test_pipeline_commands_in_order_with_the_decisions_that_matter(tmp_path, fake_pnnx):
    dataset = make_dataset(tmp_path / 'ds')
    fake = FakeRecipeRun()
    archive = detector_recipe.run_pipeline(str(dataset), str(tmp_path / 'work'), str(tmp_path / 'out' / 'pkg'),
                                           dataset_check.check_dataset, ncnn_focus_patch.patch_focus_stem,
                                           lambda text: True, epochs=3, batch_size=8, run=fake)
    flat = [' '.join(c) for c in fake.commands]
    order = [next(i for i, c in enumerate(flat) if key in c)
             for key in ('git clone', 'pip install', 'curl', 'tools/train.py', 'uamc_export_onnx.py', 'inputshape')]
    assert order == sorted(order)
    train = next(c for c in fake.commands if 'tools/train.py' in c)
    assert train[train.index('-b') + 1] == '8' and '-c' in train
    assert 'decode_in_inference = False' in detector_recipe.EXPORT_SCRIPT   # the detector decodes the grid itself
    pnnx = next(c for c in fake.commands if c[0].endswith('pnnx'))
    assert 'inputshape=[1,3,320,416]' in pnnx and 'fp16=0' in pnnx
    pips = [c for c in fake.commands if 'pip' in c and 'install' in c]
    assert '-r' not in pips[0] and ('numpy==1.26.4' in pips[0] or 'numpy>=2.1' in pips[0])
    names = zipfile.ZipFile(archive).namelist()
    assert sorted(names) == sorted(detector_recipe.PACKAGE_FILES)
    assert 'YoloV5Focus' in zipfile.ZipFile(archive).read('model.param').decode()
    exp = (tmp_path / 'work' / 'uamc_exp.py').read_text()
    assert 'self.num_classes = 12' in exp and 'self.max_epoch = 3' in exp and '(320, 416)' in exp
    assert (tmp_path / 'work' / 'yolox_data' / 'train2017').is_symlink()


def test_experiment_file_is_valid_python_for_short_runs_too():
    for epochs in (1, 2, 80):
        text = detector_recipe.experiment_source(12, '/data', 416, 320, epochs)
        ast.parse(text)
        assert f'self.max_epoch = {epochs}' in text
    assert 'self.no_aug_epochs = 0' in detector_recipe.experiment_source(12, '/data', 416, 320, 2)
    assert 'self.no_aug_epochs = 10' in detector_recipe.experiment_source(12, '/data', 416, 320, 80)


def test_expected_rows_for_the_cars_input():
    assert detector_recipe.expected_rows(416, 320) == 2730


def test_find_dataset_root_handles_an_extra_folder_and_a_zip(tmp_path):
    root = make_dataset(tmp_path / 'src' / 'inner')
    assert detector_recipe.find_dataset_root(str(tmp_path / 'src')) == str(root)
    archive, _ = kaggle_train.package_dataset(root, tmp_path / 'up')
    only_zip = tmp_path / 'input'
    only_zip.mkdir()
    (only_zip / archive.name).write_bytes(archive.read_bytes())
    found = detector_recipe.find_dataset_root(str(only_zip))
    assert (Path(found) / 'classes.txt').is_file()
    with pytest.raises(FileNotFoundError):
        detector_recipe.find_dataset_root(str(root / 'images'))


def test_a_silent_export_failure_is_an_error_not_a_missing_file_later(tmp_path):
    with pytest.raises(FileNotFoundError, match='ONNX export wrote no'):
        detector_recipe.export_onnx(str(tmp_path), 'exp.py', 'ckpt.pth', str(tmp_path / 'uamc.onnx'),
                                    run=lambda *a, **k: None)


def test_the_export_script_is_valid_python():
    ast.parse(detector_recipe.EXPORT_SCRIPT)


def test_class_list_follows_the_detectors_rule_comments_and_blank_lines_skipped(tmp_path):
    path = tmp_path / 'c.txt'
    path.write_text('# header with several words\n\nstop\n  parking  \n# more\ntraffic_light\n')
    assert detector_recipe.class_list(path) == ['stop', 'parking', 'traffic_light']
    real = Path(__file__).resolve().parents[2] / 'uamc_perception' / 'config' / 'uamc_classes.txt'
    assert detector_recipe.class_list(real) == CLASSES


def test_the_kernel_script_runs_as_a_module_and_its_settings_are_python_values():
    script = kaggle_train.kernel_script_source(kaggle_train.run_settings(2, 32))
    namespace = {'__name__': 'kernel_under_test'}
    exec(compile(script, 'train.py', 'exec'), namespace)          # a JSON 'true' here broke the first real run
    assert namespace['SETTINGS']['pretrained'] is True and namespace['SETTINGS']['epochs'] == 2
    assert callable(namespace['kernel_main'])


def test_package_pins_follow_the_python_the_runtime_has():
    old = detector_recipe.pip_packages((3, 12, 3))
    new = detector_recipe.pip_packages((3, 13, 5))
    assert 'numpy==1.26.4' in old and 'scikit-image==0.24.0' in old and 'onnx==1.17.0' in old
    assert 'numpy>=2.1' in new and not any(p.startswith(('numpy==', 'scikit-image==')) for p in new)
    assert 'pnnx==20261020' in old and 'pnnx==20261020' in new
