"""The committed decoder parity fixture must match capture.py's output."""

import sys
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data"
sys.path.insert(0, str(DATA))

import gen_sensor_decoder_fixture as gen  # noqa: E402


def test_fixture_matches_reference_decoder():
    transcript, expected = gen.build()
    assert (DATA / "sensor_decoder_transcript.txt").read_text() == transcript
    assert (DATA / "sensor_decoder_expected.txt").read_text() == expected
