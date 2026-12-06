#!/usr/bin/env python3
"""Read Dinoco sensor telemetry as JSON Lines without sending drive commands."""

import argparse
import binascii
import json
import math
import sys
import time


MAX_LINE = 128
MAX_SEQUENCE = 0xFFFFFFFF
MAX_WHEEL_GAP_US = 30_000
COUNTS_PER_REV = 4096
BANNERS = {
    b"READY,UAMC,1,SENSORS": "sensors",
    b"READY,UAMC,1,LEGACY_PWM": "legacy_pwm",
    b"FAULT,UAMC,1,PWM_ATTACH": "pwm_attach_fault",
}


class Decoder:
    """Keep only the preceding wheel sample needed to estimate shaft rate."""

    def __init__(self):
        self.previous_wheel = None

    def decode(self, raw):
        line = raw.rstrip(b"\r\n")
        if line in BANNERS:
            self.previous_wheel = None
            return {"stream": "controller", "event": BANNERS[line]}
        if not line.startswith((b"I1,", b"W1,")):
            return None  # The ESP32 ROM can print boot messages on the same port.

        try:
            payload, _, checksum = line.rpartition(b",")
            if len(checksum) != 4 or int(checksum, 16) != binascii.crc_hqx(payload, 0xFFFF):
                raise ValueError("invalid telemetry CRC")
            tag, sequence, sample_us, *fields = payload.decode("ascii").split(",")
            sequence, sample_us = int(sequence), int(sample_us)
            if not 0 <= sequence <= MAX_SEQUENCE or sample_us < 0:
                raise ValueError("invalid sample header")
            result = {"seq": sequence, "esp32_us": sample_us}
            if tag == "I1":
                result.update(self._imu(fields))
            else:
                result.update(self._wheel(fields, sequence, sample_us))
            return result
        except ValueError:
            self.previous_wheel = None
            raise

    @staticmethod
    def _imu(fields):
        valid, ax, ay, az, gx, gy, gz = map(int, fields)
        if valid not in (0, 1) or any(
            not -32768 <= value <= 32767 for value in (ax, ay, az, gx, gy, gz)
        ):
            raise ValueError("invalid IMU fields")
        return {
            "stream": "imu",
            "valid": bool(valid),
            "accel_m_s2": [ax / 100, ay / 100, az / 100] if valid else None,
            "gyro_rad_s": [gx / 900, gy / 900, gz / 900] if valid else None,
        }

    def _wheel(self, fields, sequence, sample_us):
        state, status, angle, delta = fields
        status, angle, delta = int(status), int(angle), int(delta)
        if state == "E":
            if (status, angle, delta) != (-1, -1, 0):
                raise ValueError("invalid wheel error fields")
        elif (
            state not in ("M", "B", "V")
            or status not in range(0, 0x39, 8)
            or (status == 0x20) != (state in ("B", "V"))
            or not 0 <= angle < COUNTS_PER_REV
            or not -2048 < delta < 2048
            or (state != "V" and delta != 0)
        ):
            raise ValueError("invalid wheel fields")

        previous = self.previous_wheel
        shaft_rate = None
        if state == "V" and previous is not None:
            last_sequence, last_us, last_angle = previous
            dt_us = sample_us - last_us
            expected_sequence = (last_sequence + 1) & MAX_SEQUENCE
            if sequence == expected_sequence and 0 < dt_us <= MAX_WHEEL_GAP_US:
                if (last_angle + delta) % COUNTS_PER_REV != angle:
                    raise ValueError("wheel delta disagrees with consecutive angles")
                shaft_rate = delta * math.tau * 1_000_000 / (COUNTS_PER_REV * dt_us)

        self.previous_wheel = (sequence, sample_us, angle) if state in ("B", "V") else None
        return {
            "stream": "wheel",
            "state": state,
            "magnet_status": status if status >= 0 else None,
            "raw_counts": angle if angle >= 0 else None,
            "delta_counts": delta if state == "V" else None,
            "shaft_rad_s": shaft_rate,
        }


def capture(port, seconds):
    decoder = Decoder()
    end_ns = time.monotonic_ns() + int(seconds * 1e9)
    discarding = False
    count = 0
    while time.monotonic_ns() < end_ns:
        raw = port.read_until(b"\n", MAX_LINE)
        received_ns = time.monotonic_ns()
        if not raw:
            continue
        if not raw.endswith(b"\n"):
            discarding = True
            decoder.previous_wheel = None
            continue
        if discarding:
            discarding = False
            continue
        try:
            record = decoder.decode(raw)
        except ValueError as error:
            print(f"Discarded telemetry frame ({error})", file=sys.stderr)
            continue
        if record is not None:
            record["pi_receipt_monotonic_ns"] = received_ns
            print(json.dumps(record))
            if record["stream"] != "controller":
                count += 1
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="ESP32 serial port, preferably its /dev/serial/by-id path")
    parser.add_argument("--seconds", type=float, default=10, help="capture duration (default 10)")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be a finite positive number")
    try:
        import serial
    except ImportError:
        parser.exit(1, "Install pyserial (python3-serial on Debian).\n")
    try:
        with serial.Serial(args.port, 115200, timeout=0.1, exclusive=True) as port:
            count = capture(port, args.seconds)
    except serial.SerialException as error:
        parser.exit(1, f"{error}\n")
    if count == 0:
        parser.exit(1, "No sensor telemetry frames received. Check the port and firmware.\n")


if __name__ == "__main__":
    main()
