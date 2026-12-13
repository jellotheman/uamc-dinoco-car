"""Configuration of the sim truth observer (D11), shared by the simulator launch and the
combined session.

The observer is simulation only. Its parameters are written into the run's `session.json`
(the combined session) or the standalone simulator's session file, so a recording says it was
made with perfect-sight observations and with which stated noise. Nothing from a run with the
truth observer counts as perception evidence.
"""
import math

# The documented defaults (README "Truth observer"); the C++ ObserverConfig has the same values,
# and a test in each language pins them.
DEFAULTS = {
    'seed': 1,
    'rate_hz': 10.0,
    'latency_s': 0.10,
    'dropout_probability': 0.02,
    'event_dropout_probability': 0.0,
    'range_sigma_m': 0.02,
    'bearing_sigma_rad': 0.01,
    'along_sigma_m': 0.02,
    'sign_range_m': 1.5,
    'signal_range_m': 2.3,
    'landmark_range_m': 1.5,
    'area_range_m': 1.5,
    'max_view_angle_rad': 1.309,
}

# Launch argument -> parameter. A blank argument keeps the default.
ARGUMENTS = {
    'truth_seed': 'seed',
    'truth_latency_s': 'latency_s',
    'truth_dropout': 'dropout_probability',
    'truth_event_dropout': 'event_dropout_probability',
    'truth_range_sigma_m': 'range_sigma_m',
    'truth_bearing_sigma_rad': 'bearing_sigma_rad',
    'truth_along_sigma_m': 'along_sigma_m',
    'truth_area_range_m': 'area_range_m',
}

TOPICS = ('/perception/signs', '/perception/signals', '/perception/bays', '/perception/zones',
          '/perception/landmarks')
# The truth of where the car is on the route (truth observer) and the course matcher's estimate of
# it (T5), both `RouteProgress`; a course session records both so a localizer can be scored.
# With the camera observation node on (T8b, `observation:=true`) it publishes /perception/signs and
# /perception/signals, and the truth observer's copies of those two move here, so the two sources
# never share a topic and a run can compare them. Recorded as the reference, never read by drive.
TRUTH_REFERENCE_PARAMETERS = {'signs_topic': '/sim/truth_signs', 'signals_topic': '/sim/truth_signals'}
TRUTH_REFERENCE_TOPICS = tuple(TRUTH_REFERENCE_PARAMETERS.values())
# Landmark events (`LandmarkEvent`) have two possible publishers: the truth observer (oracle) and
# the lane node's camera detector (`publish_landmarks`). One topic carries one source, enforced
# here and again at the truth observer's startup: with camera landmarks on, the truth observer's
# copies go to the reference topic and the matcher snaps to the camera's alone.
LANDMARKS_TOPIC = '/perception/landmarks'
TRUTH_LANDMARKS_TOPIC = '/sim/truth_landmarks'


def truth_landmark_parameters(camera_landmarks):
    """The truth observer's landmark parameters: where it publishes, and whether the camera also
    publishes landmarks (the node refuses to share the camera's topic)."""
    topic = TRUTH_LANDMARKS_TOPIC if camera_landmarks else LANDMARKS_TOPIC
    check_landmark_topics(topic, camera_landmarks)
    return {'landmarks_topic': topic, 'camera_landmarks': bool(camera_landmarks)}


def check_landmark_topics(truth_topic, camera_landmarks):
    if camera_landmarks and truth_topic == LANDMARKS_TOPIC:
        raise ValueError(f'the truth observer and the camera detector would both publish {LANDMARKS_TOPIC}: '
                         f'the truth observer must use {TRUTH_LANDMARKS_TOPIC} when camera landmarks are on')


# What only the camera observation node publishes (pedestrians and obstacle cars, with LiDAR range).
OBSERVATION_TOPICS = ('/perception/objects',)
# The 2-D detector's output (T8a), recorded only when `detector:=true`.
DETECTOR_TOPICS = ('/perception/detections',)
# What a session with the camera observation node records of it: its typed observations (the signs
# and signals topics are the truth observer's too, one source per topic) and the object topic.
CAMERA_OBSERVATION_TOPICS = ('/perception/signs', '/perception/signals', *OBSERVATION_TOPICS)
# What a replay carries beyond the course topics when the recording has them.
REPLAYED_OBSERVATION_TOPICS = (*OBSERVATION_TOPICS, *TRUTH_REFERENCE_TOPICS, TRUTH_LANDMARKS_TOPIC)
LOCALIZATION_TOPICS = ('/sim/route_truth', '/localization/route_progress')
INPUT_TOPICS = ('/sim/truth', '/sim/signal_truth')


def parameters(overrides=None):
    """Observer parameters: the defaults with `overrides` (parameter name -> value) applied."""
    result = dict(DEFAULTS)
    for name, value in (overrides or {}).items():
        if name not in DEFAULTS:
            raise ValueError(f'truth observer: unknown parameter {name!r}')
        if name == 'seed':
            if type(value) is not int or value < 0:
                raise ValueError(f'truth observer seed: expected a nonnegative integer, got {value!r}')
        elif type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError(f'truth observer {name}: expected a finite nonnegative number, got {value!r}')
        else:
            value = float(value)
        if name.endswith('dropout_probability') and not 0.0 <= value <= 1.0:
            raise ValueError(f'truth observer {name}: expected a probability, got {value!r}')
        if name == 'rate_hz' and not value > 0.0:
            raise ValueError('truth observer rate_hz: expected a positive rate')
        result[name] = value
    return result


def from_arguments(values):
    """Parameters from launch argument strings (`values`: argument name -> text, blank is unset)."""
    overrides = {}
    for argument, name in ARGUMENTS.items():
        text = (values.get(argument) or '').strip()
        if not text:
            continue
        try:
            overrides[name] = int(text) if name == 'seed' else float(text)
        except ValueError:
            raise ValueError(f'{argument}: expected a number, got {text!r}') from None
    return parameters(overrides)


def session_record(params):
    """What the session file says about the observer (D11)."""
    return {
        'enabled': True,
        'sim_only': True,
        'source': 'truth',
        'node': 'uamc_sim/truth_observer',
        'parameters': dict(params),
        'topics': list(TOPICS),
        'inputs': list(INPUT_TOPICS),
        'note': 'Perfect-sight observations computed from the simulator truth with the stated '
                'noise, dropout and latency. Nothing recorded from it is perception evidence.',
    }
