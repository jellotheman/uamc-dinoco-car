"""Train the detector on Kaggle from the command line (Increment 3, T8e, decision D5).

`scripts/train.sh` is the entry point. This module does the host side, in order, each step skipped
when its result is already there (so a re-run resumes, and a second run with the same inputs only
downloads):

1. package the generated dataset into one deterministic zip and hash it;
2. create (or add a version to) a PRIVATE Kaggle dataset and wait until Kaggle has processed it;
3. write a PRIVATE GPU script kernel: `train.py` is the shared recipe (`detector_recipe`) plus its two
   tested helpers, embedded verbatim, and a short main; push it;
4. poll the kernel (a plain sleep loop, this is an external job);
5. download the output and unpack model.param, model.bin, uamc_classes.txt and detector_params.yaml
   (paths filled in) into a models directory outside the repository.

The kernel name carries a hash of the dataset, the recipe text and the settings, so an unchanged
re-run re-attaches to the same kernel instead of training again, and a changed one never mistakes an
old kernel's result for its own.

The Kaggle credential is never read here: only whether a credential exists is checked, and the CLI
(a pinned release in its own virtualenv, see `scripts/train.sh`) reads it itself.
"""
import argparse
import hashlib
import inspect
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import zipfile

from uamc_sim import dataset_check, detector_recipe, ncnn_focus_patch

DATASET_SLUG = 'uamc-detector-dataset'
KERNEL_PREFIX = 'uamc-yolox-nano'
DATASET_ZIP = 'uamc_dataset.zip'
MODEL_DIR_DEFAULT = '~/.local/share/uamc/models/uamc_yolox_nano'
WORK_DIR_DEFAULT = '~/.local/share/uamc/training'
ACCELERATOR = 'NvidiaTeslaT4'
TOKEN_FILES = ('~/.kaggle/access_token', '~/.kaggle/kaggle.json')
TOKEN_ENV = ('KAGGLE_API_TOKEN', 'KAGGLE_KEY')

SETUP_MESSAGE = '''No Kaggle credential found. One-time setup (a few minutes, done by you, in a browser):
  1. Create a Kaggle account at https://www.kaggle.com and verify your phone number
     (Kaggle only gives GPU and internet to verified accounts).
  2. https://www.kaggle.com/settings/api > "Generate New Token". Copy it.
  3. In WSL:  mkdir -p ~/.kaggle && cat > ~/.kaggle/access_token   (paste, Enter, Ctrl-D)
              chmod 600 ~/.kaggle/access_token
     Never paste the token into a chat, a file in the repository or a command line.
Then run the same command again.'''


class TrainError(RuntimeError):
    """A failure with a message meant to be read by the person running the command."""


# --- credential and CLI -------------------------------------------------------------------------

def credential_present(environ=None, home=None):
    """True when a Kaggle credential exists. Looks at names only; never opens or prints the secret."""
    environ = os.environ if environ is None else environ
    if any(environ.get(name) for name in TOKEN_ENV):
        return True
    for template in TOKEN_FILES:
        path = Path(template.replace('~', str(home), 1)) if home else Path(template).expanduser()
        if path.is_file():
            return True
    return False


class KaggleCli:
    """The `kaggle` command. One method, `__call__(args) -> (return code, text)`; tests replace it."""

    def __init__(self, executable='kaggle'):
        self.executable = executable

    def __call__(self, args, cwd=None):
        try:
            done = subprocess.run([self.executable, *args], cwd=cwd, text=True, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT)
        except FileNotFoundError:
            raise TrainError(f'{self.executable} not found: run scripts/train.sh, which installs it') from None
        return done.returncode, done.stdout


def kaggle_ok(cli, args, what, cwd=None):
    code, text = cli(args, cwd=cwd)
    if code != 0:
        raise TrainError(f'kaggle {" ".join(args[:2])} failed ({what}):\n{text.strip()}')
    return text


def kaggle_username(cli, given=None, environ=None):
    environ = os.environ if environ is None else environ
    name = given or environ.get('KAGGLE_USERNAME')
    if name:
        return name
    code, text = cli(['config', 'view'])
    match = re.search(r'username\W+([A-Za-z0-9_.-]+)', text) if code == 0 else None
    if not match:
        raise TrainError('Could not learn the Kaggle username. Give --username NAME (it is not secret).\n'
                         + text.strip())
    return match.group(1)


# --- packaging and metadata ---------------------------------------------------------------------

def package_dataset(dataset_dir, destination):
    """Zip the generated dataset's contents (the classes, annotations, images and labels, not the
    evaluation output folders) into destination/uamc_dataset.zip, byte-identical for identical
    content (fixed timestamps, sorted names). Returns (zip path, sha256)."""
    root = Path(dataset_dir).resolve()
    if not (root / 'classes.txt').is_file() or not (root / 'annotations').is_dir():
        raise TrainError(f'{root} is not a generated dataset (no classes.txt and annotations/). '
                         'Make one with ./scripts/dataset.sh generate.')
    dataset_check.check_dataset(root)
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=True)
    archive = destination / DATASET_ZIP
    names = sorted(str(p.relative_to(root)) for p in root.rglob('*')
                   if p.is_file() and not p.relative_to(root).parts[0].startswith('eval-'))
    partial = archive.with_suffix('.partial')
    with zipfile.ZipFile(partial, 'w', zipfile.ZIP_STORED) as bundle:
        for name in names:
            info = zipfile.ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
            info.external_attr = 0o644 << 16
            bundle.writestr(info, (root / name).read_bytes())
    partial.replace(archive)
    return archive, detector_recipe.file_sha256(archive)


def dataset_metadata(owner, title='UAMC detector dataset'):
    return {'title': title, 'id': f'{owner}/{DATASET_SLUG}', 'licenses': [{'name': 'other'}]}


def kernel_metadata(owner, slug, dataset_ref):
    return {'id': f'{owner}/{slug}', 'title': slug, 'code_file': 'train.py', 'language': 'python',
            'kernel_type': 'script', 'is_private': True, 'enable_gpu': True, 'enable_internet': True,
            'machine_shape': ACCELERATOR, 'dataset_sources': [dataset_ref], 'competition_sources': [],
            'kernel_sources': [], 'model_sources': []}


KERNEL_MAIN = '''

# ---- the kernel's own main: Kaggle's paths around the shared recipe ----------------------------------
SETTINGS = {settings}


def kernel_main():
    import tempfile
    root = find_dataset_root('/kaggle/input')
    temp = '/kaggle/temp' if os.path.isdir('/kaggle/temp') else tempfile.mkdtemp()
    work = os.path.join(temp, 'recipe')
    out_dir = os.path.join(temp, PACKAGE_NAME)
    print('dataset at', root, '; settings', SETTINGS, flush=True)
    archive = run_pipeline(root, work, out_dir, check_dataset, patch_focus_stem, verify_focus_order, **SETTINGS)
    os.makedirs('/kaggle/working', exist_ok=True)
    shutil.copy(archive, '/kaggle/working')
    shutil.copy(os.path.join(work, 'train.log'), '/kaggle/working')
    print('done:', os.listdir('/kaggle/working'), flush=True)


if __name__ == '__main__':
    kernel_main()
'''


def kernel_script_source(settings):
    """train.py: the three tested modules verbatim (dataset check, Focus patch, the recipe) and a main."""
    parts = ['# Generated by uamc_sim.kaggle_train: do not edit, edit detector_recipe.py instead.\n']
    for module in (dataset_check, ncnn_focus_patch, detector_recipe):
        parts.append(f'\n# ---- uamc_sim/{module.__name__.split(".")[-1]}.py, embedded verbatim ----\n')
        parts.append(inspect.getsource(module))
    parts.append(KERNEL_MAIN.format(settings=repr(dict(sorted(settings.items())))))
    return ''.join(parts)


def run_settings(epochs, batch_size):
    return {'epochs': epochs, 'batch_size': batch_size, 'input_w': detector_recipe.INPUT_W,
            'input_h': detector_recipe.INPUT_H, 'pretrained': True}


def kernel_slug(dataset_sha, script_text):
    """Name the kernel after what it runs on and what it runs, so an unchanged re-run is the same kernel."""
    digest = hashlib.sha256((dataset_sha + script_text).encode()).hexdigest()[:10]
    return f'{KERNEL_PREFIX}-{digest}'


# --- status, output --------------------------------------------------------------------------

def parse_status(text):
    """queued | running | complete | error | cancelled | unknown, from `kaggle kernels status` text."""
    lowered = text.lower()
    for word, state in (('complete', 'complete'), ('error', 'error'), ('cancel', 'cancelled'),
                        ('running', 'running'), ('queued', 'queued')):
        if word in lowered:
            return state
    return 'unknown'


def wait_for_kernel(cli, ref, poll_seconds=90, max_seconds=4 * 3600, sleep=time.sleep, clock=time.monotonic,
                    say=print):
    """Poll until the kernel stops. Returns the final state; raises on a timeout (the kernel keeps
    running on Kaggle: run the command again to re-attach)."""
    started = clock()
    last = None
    unknown = 0
    while True:
        code, text = cli(['kernels', 'status', ref])
        state = parse_status(text) if code == 0 else 'unknown'
        if state == 'unknown':
            unknown += 1
            if unknown >= 5:
                raise TrainError(f'kaggle kernels status gave no usable answer five times in a row:\n{text.strip()}')
        else:
            unknown = 0
        if state != last:
            say(f'kernel {ref}: {state} ({int(clock() - started)} s)')
            last = state
        if state in ('complete', 'error', 'cancelled'):
            return state
        if clock() - started > max_seconds:
            raise TrainError(f'kernel {ref} still {state} after {max_seconds} s. It keeps running on Kaggle; '
                             'run the same command again to re-attach.')
        sleep(poll_seconds)


def unpack_output(output_dir, models_dir):
    """Take the zip (or the loose files) a kernel wrote, check them, and put the four detector files in
    `models_dir`, with detector_params.yaml pointing at that directory. Returns the params file path."""
    output_dir, models_dir = Path(output_dir), Path(models_dir)
    archives = sorted(output_dir.rglob(detector_recipe.PACKAGE_NAME + '.zip'))
    models_dir.mkdir(parents=True, exist_ok=True)
    if archives:
        with zipfile.ZipFile(archives[0]) as bundle:
            for name in detector_recipe.PACKAGE_FILES:
                if name not in bundle.namelist():
                    raise TrainError(f'{archives[0].name} has no {name}')
                (models_dir / name).write_bytes(bundle.read(name))
    else:
        for name in detector_recipe.PACKAGE_FILES:
            found = sorted(output_dir.rglob(name))
            if not found:
                raise TrainError(f'kernel output has neither {detector_recipe.PACKAGE_NAME}.zip nor {name}')
            (models_dir / name).write_bytes(found[0].read_bytes())
    param = (models_dir / 'model.param').read_text()
    if not param.startswith('7767517'):
        raise TrainError('model.param is not an NCNN param file')
    if 'Tensor.slice' in param:
        raise TrainError('model.param still has Tensor.slice layers (the Focus patch did not run)')
    if not (models_dir / 'model.bin').stat().st_size:
        raise TrainError('model.bin is empty')
    params = models_dir / 'detector_params.yaml'
    params.write_text(params.read_text().replace('/ABSOLUTE/PATH', str(models_dir.resolve())))
    return params


def class_check(models_dir, dataset_dir):
    """The model's class list must be the dataset's (the detector indexes classes by line)."""
    mine = detector_recipe.class_list(Path(models_dir) / 'uamc_classes.txt')
    theirs = detector_recipe.class_list(Path(dataset_dir) / 'classes.txt')
    if mine != theirs:
        raise TrainError(f'class list of the trained model {mine} differs from the dataset {theirs}')


# --- the run --------------------------------------------------------------------------------

class RunState:
    """Small JSON record of what is already done, beside the run's files."""

    def __init__(self, path):
        self.path = Path(path)
        self.data = json.loads(self.path.read_text()) if self.path.exists() else {}

    def get(self, key, default=None):
        return self.data.get(key, default)

    def set(self, **values):
        self.data.update(values)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.data, indent=1, sort_keys=True))


def plan_text(dataset_dir, models_dir, work_dir, epochs, batch_size, owner, slug=None):
    slug = slug or f'{KERNEL_PREFIX}-<hash>'
    return '\n'.join([
        f'Plan (dry run, nothing is uploaded or started):',
        f'  1. zip {dataset_dir} as {work_dir}/upload/{DATASET_ZIP}',
        f'  2. private Kaggle dataset {owner}/{DATASET_SLUG}: create, or add a version if the content changed',
        f'  3. private GPU script kernel {owner}/{slug}: YOLOX-nano 0.3.0, {epochs} epochs, batch {batch_size}, '
        f'{detector_recipe.INPUT_W}x{detector_recipe.INPUT_H}, accelerator {ACCELERATOR}, internet on',
        f'  4. poll its status until it stops (a re-run re-attaches to a running kernel)',
        f'  5. download the output, unpack model.param, model.bin, uamc_classes.txt, detector_params.yaml '
        f'into {models_dir}',
        f'  6. (train.sh) offline evaluation on the hold-out, table beside the model'])


def ensure_dataset(cli, owner, upload_dir, sha, state, say=print, sleep=time.sleep, wait_seconds=1800):
    ref = f'{owner}/{DATASET_SLUG}'
    if state.get('dataset_sha') == sha and state.get('dataset_ref') == ref:
        say(f'dataset {ref}: already uploaded for this content, skipping')
        return ref
    (Path(upload_dir) / 'dataset-metadata.json').write_text(json.dumps(dataset_metadata(owner), indent=1))
    exists = cli(['datasets', 'status', ref])[0] == 0
    if exists:
        say(f'dataset {ref} exists: adding a version')
        kaggle_ok(cli, ['datasets', 'version', '-p', str(upload_dir), '-m', f'content {sha[:12]}'],
                  'new dataset version')
    else:
        say(f'creating the private dataset {ref}')
        code, text = cli(['datasets', 'create', '-p', str(upload_dir)])
        if code != 0 and re.search(r'already|in use|exists', text, re.I):
            kaggle_ok(cli, ['datasets', 'version', '-p', str(upload_dir), '-m', f'content {sha[:12]}'],
                      'new dataset version')
        elif code != 0:
            raise TrainError(f'kaggle datasets create failed:\n{text.strip()}')
    waited = 0
    while True:
        code, text = cli(['datasets', 'status', ref])
        if code == 0 and 'ready' in text.lower():
            break
        if waited >= wait_seconds:
            raise TrainError(f'dataset {ref} not ready after {wait_seconds} s (status: {text.strip()}). Re-run later.')
        sleep(10)
        waited += 10
    state.set(dataset_sha=sha, dataset_ref=ref)
    return ref


def run(argv=None, cli=None, say=print, sleep=time.sleep, environ=None, home=None):
    parser = argparse.ArgumentParser(prog='train', description=__doc__.split('\n')[0])
    parser.add_argument('dataset', help='a dataset directory made by dataset.sh generate')
    parser.add_argument('--epochs', type=int, default=detector_recipe.EPOCHS)
    parser.add_argument('--batch-size', type=int, default=detector_recipe.BATCH_SIZE)
    parser.add_argument('--models-dir', default=MODEL_DIR_DEFAULT)
    parser.add_argument('--work-dir', default=WORK_DIR_DEFAULT)
    parser.add_argument('--username', help='Kaggle username (not secret); default: from the CLI')
    parser.add_argument('--kaggle', default='kaggle', help='the kaggle CLI executable')
    parser.add_argument('--poll-seconds', type=int, default=90)
    parser.add_argument('--max-hours', type=float, default=4.0)
    parser.add_argument('--retrain', action='store_true', help='run the kernel again even if it finished')
    parser.add_argument('--dry-run', action='store_true', help='print the plan; touch nothing')
    parser.add_argument('--smoke', action='store_true', help='2 epochs, to try the whole path')
    args = parser.parse_args(argv)
    epochs = 2 if args.smoke else args.epochs
    dataset_dir = str(Path(args.dataset).expanduser().resolve())
    models_dir = Path(args.models_dir).expanduser()
    work_dir = Path(args.work_dir).expanduser() / ('smoke' if args.smoke else 'default')
    cli = cli or KaggleCli(args.kaggle)

    if args.dry_run:
        owner = args.username or (environ or os.environ).get('KAGGLE_USERNAME') or '<your-kaggle-username>'
        say(plan_text(dataset_dir, models_dir, work_dir, epochs, args.batch_size, owner))
        say('credential: ' + ('found' if credential_present(environ, home) else 'MISSING\n' + SETUP_MESSAGE))
        return 0
    if not credential_present(environ, home):
        say(SETUP_MESSAGE)
        return 3

    owner = kaggle_username(cli, args.username, environ)
    state = RunState(work_dir / 'state.json')
    archive, sha = package_dataset(dataset_dir, work_dir / 'upload')
    say(f'dataset zip {archive} ({archive.stat().st_size >> 20} MiB), sha256 {sha[:12]}')
    dataset_ref = ensure_dataset(cli, owner, work_dir / 'upload', sha, state, say=say, sleep=sleep)

    settings = run_settings(epochs, args.batch_size)
    script = kernel_script_source(settings)
    slug = kernel_slug(sha, script)
    ref = f'{owner}/{slug}'
    kernel_dir = work_dir / 'kernel' / slug
    kernel_dir.mkdir(parents=True, exist_ok=True)
    (kernel_dir / 'train.py').write_text(script)
    (kernel_dir / 'kernel-metadata.json').write_text(json.dumps(kernel_metadata(owner, slug, dataset_ref), indent=1))

    output_dir = work_dir / 'output' / slug
    if state.get('kernel') == slug and state.get('kernel_state') == 'complete' and not args.retrain \
            and list(output_dir.rglob(detector_recipe.PACKAGE_NAME + '.zip')):
        say(f'kernel {ref}: finished earlier, using the downloaded output')
    else:
        pushed = state.get('kernel') == slug and state.get('kernel_state') in ('pushed', 'running', 'queued')
        if not pushed or args.retrain:
            say(f'pushing kernel {ref} (private, GPU {ACCELERATOR}, internet on)')
            kaggle_ok(cli, ['kernels', 'push', '-p', str(kernel_dir)], 'kernel push')
            state.set(kernel=slug, kernel_state='pushed')
        else:
            say(f'kernel {ref} was pushed earlier: re-attaching')
        final = wait_for_kernel(cli, ref, args.poll_seconds, int(args.max_hours * 3600), sleep=sleep, say=say)
        state.set(kernel=slug, kernel_state=final)
        output_dir.mkdir(parents=True, exist_ok=True)
        code, text = cli(['kernels', 'output', ref, '-p', str(output_dir), '--force'])
        if final != 'complete':
            logs = sorted(output_dir.rglob('*.log'))
            tail = '\n'.join(logs[0].read_text(errors='replace').splitlines()[-30:]) if logs else text.strip()
            raise TrainError(f'kernel {ref} ended as {final}. Last log lines:\n{tail}')
        if code != 0:
            raise TrainError(f'kaggle kernels output failed:\n{text.strip()}')

    params = unpack_output(output_dir, models_dir)
    class_check(models_dir, dataset_dir)
    state.set(models_dir=str(models_dir))
    say(f'model files in {models_dir}')
    say(f'DETECTOR_PARAMS={params}')
    return 0


def main():
    try:
        sys.exit(run())
    except TrainError as error:
        print(f'train: {error}', file=sys.stderr)
        sys.exit(1)


if __name__ == '__main__':
    main()
