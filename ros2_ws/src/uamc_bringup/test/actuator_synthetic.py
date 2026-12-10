"""Synthetic actuator_sweep recordings with a known truth, for the actuator_fit tests.

The writer produces exactly the JSON lines the C++ recorder writes (schema
uamc-actuator-sweep/1), so the fit is tested on the real file format. A recording is built from a
truth: a throttle-to-speed curve with a dead band, a steering table of (command, angle) points, a
first-order lag on speed and on the steering servo, sensor noise, and the plan the C++ tool builds.
Run as a script it writes one throttle and one steer recording into a directory:

    python3 actuator_synthetic.py OUT_DIR
"""

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import random
import sys

WHEELBASE = 0.232
T0_NS = 5_000_000_000_000  # an arbitrary steady-clock origin


def interpolate(points, x):
    """Piecewise-linear value at x of sorted (x, y) points, held flat beyond the ends."""
    if x <= points[0][0]:
        return points[0][1]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return points[-1][1]


@dataclass
class Truth:
    # Throttle: nothing moves up to `dead_throttle`; above it the speed jumps to `jump_speed`
    # and then rises `slope` m/s per unit of throttle.
    dead_throttle: float = 0.18
    jump_speed: float = 0.06
    slope: float = 2.4
    speed_tau_s: float = 0.35
    # Optional override: speed as a function of throttle (for dips and stalls).
    speed_curve: object = None
    # Steering: (command, angle rad) points, angle positive left. The default is a car whose
    # positive command steers right, with a centre offset of 0.03 and the hand-measured locks
    # (0.341 m left, 0.410 m right).
    steer_points: tuple = (
        (-1.0, math.atan(WHEELBASE / 0.341)), (-0.5, 0.30), (0.03, 0.0), (0.5, -0.26),
        (1.0, -math.atan(WHEELBASE / 0.410)))
    servo_tau_s: float = 0.12
    gyro_noise: float = 0.004
    speed_noise: float = 0.004

    def target_speed(self, throttle):
        if self.speed_curve is not None:
            return self.speed_curve(throttle)
        if throttle <= self.dead_throttle:
            return 0.0
        return self.jump_speed + self.slope * (throttle - self.dead_throttle - 0.01) \
            if throttle > self.dead_throttle + 0.01 else self.jump_speed

    def angle(self, steer):
        return interpolate(list(self.steer_points), steer)


@dataclass
class Options:
    mode: str = 'throttle'
    steps: tuple = ()
    steer: float = 0.0           # throttle mode: the steering value used
    throttle: float = 0.30       # steer mode: the throttle used
    hold_s: float = 2.5
    gap_s: float = 2.0
    arming_s: float = 3.0
    seed: int = 1
    # Recording damage, for the rejection tests.
    drop_wheel_in_step: int = -1      # no wheel samples during this step's steady part
    gap_wheel_in_step: int = -1       # a 0.3 s hole in the wheel samples in this step
    abort_after_step: int = -1        # the run ends aborted after this step
    no_end_record: bool = False
    speed_scale_by_step: dict = field(default_factory=dict)
    # Operator-paced schedule: the neutral before each step is a pause of this many seconds
    # (cmd phase 'pause', pause_start/pause_end events) instead of the plan's fixed gap.
    pause_s: float = 0.0
    header: dict = field(default_factory=dict)


def throttle_steps(start=0.15, stop=0.45, step=0.025):
    count = int(math.floor((stop - start) / step + 1e-9)) + 1
    return tuple(round(start + step * i, 6) for i in range(count))


def steer_steps(points=9, limit=1.0):
    half = (points - 1) // 2
    return tuple(limit * i / half for i in range(-half, half + 1))


def plan_for(options):
    plan = [dict(phase='arming', step=-1, steer=0.0, throttle=0.0, duration_s=options.arming_s,
                 label='arming neutral')]
    for index, value in enumerate(options.steps):
        steer = options.steer if options.mode == 'throttle' else value
        throttle = value if options.mode == 'throttle' else options.throttle
        plan.append(dict(phase='neutral', step=index, steer=steer, throttle=0.0,
                         duration_s=options.gap_s, label=f'neutral before step {index + 1}'))
        plan.append(dict(phase='step', step=index, steer=steer, throttle=throttle,
                         duration_s=options.hold_s, label=f'step {index + 1}'))
    plan.append(dict(phase='neutral', step=len(options.steps), steer=plan[-1]['steer'],
                     throttle=0.0, duration_s=options.gap_s, label='final neutral'))
    return plan


def header_for(options, plan):
    header = {
        'type': 'header', 'schema': 'uamc-actuator-sweep/1', 'mode': options.mode,
        'started_utc': '2026-12-11T10:00:00Z', 'profile_revision': 'physical-2026-12-10-8',
        'profile_path': '/x/physical_vehicle.yaml',
        'device': '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B15011164-if00',
        'firmware_banner': 'READY,UAMC,1,LEGACY_PWM', 'wheelbase_m': WHEELBASE,
        'max_steering_rad': 0.515, 'wheel_forward_sign': -1, 'gyro_scale': [1.0, 1.0, 1.07],
        'gyro_bias_enabled': True, 'imu_rpy': [0.0, 0.0, -math.pi / 2],
        'note': 'tile floor, full battery', 'paced': bool(options.pause_s), 'limits': {'throttle_ceiling': 0.45},
        'argv': ['actuator_sweep', options.mode], 'plan': plan}
    header.update(options.header)
    return header


def write_recording(path, truth, options):
    """Write a recording; returns the plan."""
    rng = random.Random(options.seed)
    plan = plan_for(options)
    lines = [json.dumps(header_for(options, plan))]

    # Walk the plan in 1 ms ticks with the car's state, emitting cmd/imu/wheel records.
    t = 0.0
    speed = 0.0
    angle = 0.0
    wheel_next = 0.0
    imu_next = 0.0
    cmd_next = 0.0
    ended = None
    steady_hole = {}
    for item in plan:
        start = t
        duration = item['duration_s']
        phase = item['phase']
        if options.pause_s and phase == 'neutral' and item['label'].startswith('neutral before'):
            duration = options.pause_s
            phase = 'pause'
            lines.append(json.dumps({'type': 'event', 't_ns': T0_NS + int(t * 1e9),
                                     'event': 'pause_start', 'step': step}))
        end = t + duration
        step = item['step']
        while t < end:
            if t >= cmd_next:
                lines.append(json.dumps({
                    'type': 'cmd', 't_ns': T0_NS + int(t * 1e9), 'phase': phase,
                    'step': step, 'steer': item['steer'], 'throttle': item['throttle'],
                    'sent': True}))
                cmd_next += 0.05
            target = truth.target_speed(item['throttle'])
            target *= options.speed_scale_by_step.get(step, 1.0) if item['phase'] == 'step' else 1.0
            speed += (target - speed) * (0.001 / truth.speed_tau_s)
            angle += (truth.angle(item['steer']) - angle) * (0.001 / truth.servo_tau_s)
            in_step = item['phase'] == 'step'
            elapsed = t - start
            skip_wheel = in_step and step == options.drop_wheel_in_step and elapsed > 0.8
            if (in_step and step == options.gap_wheel_in_step
                    and 0.5 * item['duration_s'] + 0.2 < elapsed < 0.5 * item['duration_s'] + 0.6):
                skip_wheel = True
            if t >= wheel_next:
                if not skip_wheel:
                    lines.append(json.dumps({
                        'type': 'wheel', 't_ns': T0_NS + int(t * 1e9) + 2_000_000,
                        'rx_ns': T0_NS + int(t * 1e9) + 5_000_000,
                        'speed': speed + rng.gauss(0.0, truth.speed_noise)}))
                wheel_next += 0.01
            if t >= imu_next:
                yaw = speed * math.tan(angle) / WHEELBASE
                gyro = yaw + rng.gauss(0.0, truth.gyro_noise)
                lines.append(json.dumps({
                    'type': 'imu', 't_ns': T0_NS + int(t * 1e9) + 3_000_000,
                    'rx_ns': T0_NS + int(t * 1e9) + 8_000_000, 'gyro_z': gyro,
                    'gyro_base': [0.0, 0.0, gyro]}))
                imu_next += 0.02
            t += 0.001
        if phase == 'pause':
            lines.append(json.dumps({'type': 'event', 't_ns': T0_NS + int(t * 1e9),
                                     'event': 'pause_end', 'step': step}))
        if in_step and step == options.abort_after_step:
            ended = 'aborted'
            break
    if not options.no_end_record:
        status = ended or 'completed'
        lines.append(json.dumps({
            'type': 'end', 't_ns': T0_NS + int(t * 1e9), 'status': status,
            'reason': 'operator pressed Enter' if ended else 'plan completed'}))
    Path(path).write_text('\n'.join(lines) + '\n')
    return plan


def main(argv):
    out = Path(argv[1])
    out.mkdir(parents=True, exist_ok=True)
    truth = Truth()
    write_recording(out / 'throttle.jsonl', truth, Options(
        mode='throttle', steps=throttle_steps(0.15, 0.45, 0.025)))
    write_recording(out / 'steer.jsonl', truth, Options(
        mode='steer', steps=steer_steps(9), hold_s=4.0, throttle=0.30))


if __name__ == '__main__':
    main(sys.argv)
