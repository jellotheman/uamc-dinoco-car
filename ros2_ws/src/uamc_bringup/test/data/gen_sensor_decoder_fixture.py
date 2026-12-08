#!/usr/bin/env python3
"""Regenerate the shared decoder parity fixture.

Writes sensor_decoder_transcript.txt (raw serial lines) and
sensor_decoder_expected.txt (one line per input line) from the reference
uamc_firmware/capture.py Decoder. The C++ TelemetryDecoder test replays the
transcript and must reproduce the expected file. Run from anywhere:

    python3 gen_sensor_decoder_fixture.py
"""

import binascii
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "uamc_firmware"))

import capture  # noqa: E402


def frame(payload):
    return f"{payload},{binascii.crc_hqx(payload.encode('ascii'), 0xFFFF):04X}"


def bad_crc(payload):
    good = frame(payload)
    return good[:-1] + ("0" if good[-1] != "0" else "1")


def transcript_lines():
    f = frame
    return [
        "ets Jun  8 2016 00:22:57",
        "READY,UAMC,1,SENSORS",
        f("I1,0,2000000,0,0,0,0,0,0,0"),
        f("I1,1,2020000,1,981,-50,200,900,-1800,45"),
        f("I1,2,2040000,1,-32768,32767,0,-32768,32767,1"),
        bad_crc("I1,3,2060000,1,1,2,3,4,5,6"),
        f("I1,4,2080000,2,0,0,0,0,0,0"),
        f("I1,5,2100000,1,40000,0,0,0,0,0"),
        f("I1,6,2120000,1,0,0,0,0,0"),
        f("I1,4294967296,2140000,1,0,0,0,0,0,0"),
        f("I1,7,-1,1,0,0,0,0,0,0"),
        # wheel: baseline, rate, gap, exact 30 ms, 30.001 ms
        f("W1,0,100000,M,0,0,0"),
        f("W1,1,110000,B,32,1000,0"),
        f("W1,2,120000,V,32,1010,10"),
        f("W1,3,130000,V,32,1000,-10"),
        f("W1,5,150000,V,32,1000,0"),
        f("W1,6,180000,V,32,1001,1"),
        f("W1,7,210001,V,32,1002,1"),
        f("W1,8,210001,V,32,1003,1"),
        f("W1,9,200000,V,32,1004,1"),
        # angle wrap, error state clears baseline
        f("W1,10,300000,B,32,4095,0"),
        f("W1,11,310000,V,32,1,2"),
        f("W1,12,320000,E,-1,-1,0"),
        f("W1,13,330000,V,32,3,2"),
        f("W1,14,340000,V,32,5,2"),
        f("W1,15,350000,M,0,0,0"),
        f("W1,16,360000,V,32,9,1"),
        # rejections clear the baseline
        f("W1,17,370000,B,32,100,0"),
        bad_crc("W1,18,380000,V,32,101,1"),
        f("W1,19,390000,V,32,102,1"),
        f("W1,20,400000,B,32,200,0"),
        f("W1,21,410000,V,32,210,5"),
        f("W1,22,420000,V,32,211,1"),
        f("W1,23,430000,X,32,211,0"),
        f("W1,24,440000,V,32,4096,1"),
        f("W1,25,450000,V,32,10,2048"),
        f("W1,26,460000,B,32,10,1"),
        f("W1,27,470000,V,0,10,1"),
        f("W1,28,480000,M,32,10,0"),
        f("W1,29,490000,V,5,10,1"),
        f("W1,30,500000,E,0,0,0"),
        f("W1,31,510000,V,32,10"),
        f("W1,32,520000,V,32,10,1,9"),
        f("W1,-3,530000,B,32,10,0"),
        # sequence wrap at 2**32
        f("W1,4294967294,600000,B,32,50,0"),
        f("W1,4294967295,610000,V,32,51,1"),
        f("W1,0,620000,V,32,52,1"),
        # banner mid-stream clears the baseline, then ESP32 clock restarts
        "READY,UAMC,1,SENSORS",
        f("W1,1,10000,V,32,53,1"),
        f("W1,2,20000,B,32,53,0"),
        f("W1,3,30000,V,32,54,1"),
        f("W1,4,5000,V,32,55,1"),
        "READY,UAMC,1,LEGACY_PWM",
        "FAULT,UAMC,1,PWM_ATTACH",
        "W1,1",
        "I1,",
    ]


def fmt(value):
    return "-" if value is None else repr(value)


def expected(decoder, line):
    try:
        out = decoder.decode(line.encode("ascii") + b"\r\n")
    except ValueError:
        return "rejected"
    if out is None:
        return "ignored"
    if out["stream"] == "controller":
        return f"banner {out['event']}"
    if out["stream"] == "imu":
        values = (out["accel_m_s2"] or [None] * 3) + (out["gyro_rad_s"] or [None] * 3)
        return " ".join(
            ["imu", str(out["seq"]), str(out["esp32_us"]), str(int(out["valid"]))]
            + [fmt(v) for v in values]
        )
    return " ".join(
        ["wheel", str(out["seq"]), str(out["esp32_us"]), out["state"]]
        + [fmt(out[k]) for k in ("magnet_status", "raw_counts", "delta_counts", "shaft_rad_s")]
    )


def build():
    lines = transcript_lines()
    decoder = capture.Decoder()
    return "\n".join(lines) + "\n", "\n".join(expected(decoder, l) for l in lines) + "\n"


if __name__ == "__main__":
    transcript, result = build()
    (HERE / "sensor_decoder_transcript.txt").write_text(transcript)
    (HERE / "sensor_decoder_expected.txt").write_text(result)
