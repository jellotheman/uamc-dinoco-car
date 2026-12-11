"""Keep oracle observation runs out of the camera evidence (Increment 3, stage B review M2).

`test-sim.sh observe` with the oracle detector publishes boxes projected from the simulator's true
poses on /perception/detections, so the observation node republishes them as camera observations.
That measures the observation step; it is not perception evidence (D11). The run keeps no bag, and
its session file says so, so nothing can later replay or archive it as a camera run.
"""
import json
from pathlib import Path
import shutil


def discard_oracle_recording(session_dir):
    """Remove everything but `session.json` and mark that file `oracle: true`."""
    session_dir = Path(session_dir)
    for entry in session_dir.iterdir():
        if entry.name == 'session.json':
            continue
        if entry.is_dir():
            shutil.rmtree(entry)
        else:
            entry.unlink()
    path = session_dir / 'session.json'
    settings = json.loads(path.read_text())
    settings['oracle'] = True
    path.write_text(json.dumps(settings, indent=2) + '\n')


def refuse_oracle_session(settings):
    """Replay is camera evidence for the topics it checks; an oracle session is not."""
    assert not settings.get('oracle'), (
        'This session is marked oracle: its observations came from boxes projected from the '
        "simulator's true poses and are not camera evidence")


def detector_names_model(params_file):
    """True when the detector parameter file gives some node a non-empty `model_param`."""
    import yaml
    with open(params_file, encoding='utf-8') as handle:
        document = yaml.safe_load(handle) or {}
    for node in document.values():
        parameters = (node or {}).get('ros__parameters', {}) if isinstance(node, dict) else {}
        if str(parameters.get('model_param', '') or '').strip():
            return True
    return False


def require_detector_model(params_file, oracle):
    """A course session that hands the signs and signals to the camera observation node needs a
    detector that can publish them (stage B review S11); an idle one would starve every consumer
    silently. The oracle run (a script publishes the boxes) says so with `oracle_detections:=true`."""
    if oracle or detector_names_model(params_file):
        return
    raise ValueError(
        f'observation:=true in a course session hands /perception/signs and /perception/signals '
        f'to the camera observation node, but detector_params {params_file} names no model '
        f'(model_param is empty), so nothing would publish them. Give a model, or '
        f'oracle_detections:=true when a script publishes the detections (never perception evidence).')
