"""Tests for the encoder-driven retry policy."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from calibrator import Calibrator, Element, EncoderConfig, MachineConfig, ToleranceViolation
from encoder import Encoder, EncoderReading
from grbl import GrblController
from simulator import SimulatedGrblSerial


class FlakyEncoder:
    """Reports out-of-tolerance the first N times, then reports the true position."""

    def __init__(self, fail_first_n: int, bad_delta_mm: float = 1.0):
        self.fail_first_n = fail_first_n
        self.bad_delta_mm = bad_delta_mm
        self.reads = 0

    def read(self, hint_x: float = 0.0, hint_y: float = 0.0) -> EncoderReading:
        self.reads += 1
        if self.reads <= self.fail_first_n:
            return EncoderReading(x_mm=hint_x + self.bad_delta_mm, y_mm=hint_y)
        return EncoderReading(x_mm=hint_x, y_mm=hint_y)

    def close(self) -> None:
        pass


def _machine() -> MachineConfig:
    return MachineConfig(
        work_area_x=59.0, work_area_y=59.0,
        feed_rate=500.0, travel_feed_rate=1500.0, safe_z=5.0,
        init_gcode=["G21", "G90"], home_first=True, return_to_origin=True,
    )


def _one_element() -> list[Element]:
    return [Element("front-left", 10.0, 10.0, wait_for_operator=False)]


def test_retry_recovers_after_transient_failure():
    ser = SimulatedGrblSerial()
    ctrl = GrblController(ser, wake_delay_seconds=0.0)
    enc = FlakyEncoder(fail_first_n=1)
    cfg = EncoderConfig(enabled=True, tolerance_mm=0.05,
                        action_on_out_of_tolerance="abort", max_retries=2)
    cal = Calibrator(ctrl, _machine(), _one_element(),
                     encoder=enc, encoder_config=cfg)
    results = cal.run()  # should NOT raise — retry saves us
    assert len(results) == 1
    assert results[0].within_tolerance is True
    assert enc.reads == 2  # one failed read, then one good read


def test_retry_gives_up_and_aborts_after_max_retries():
    ser = SimulatedGrblSerial()
    ctrl = GrblController(ser, wake_delay_seconds=0.0)
    enc = FlakyEncoder(fail_first_n=99)  # always fails
    cfg = EncoderConfig(enabled=True, tolerance_mm=0.05,
                        action_on_out_of_tolerance="abort", max_retries=2)
    cal = Calibrator(ctrl, _machine(), _one_element(),
                     encoder=enc, encoder_config=cfg)
    with pytest.raises(ToleranceViolation):
        cal.run()
    assert enc.reads == 3  # attempt 1 + 2 retries = 3 encoder reads


def test_max_retries_zero_matches_old_behavior():
    ser = SimulatedGrblSerial()
    ctrl = GrblController(ser, wake_delay_seconds=0.0)
    enc = FlakyEncoder(fail_first_n=99)
    cfg = EncoderConfig(enabled=True, tolerance_mm=0.05,
                        action_on_out_of_tolerance="abort", max_retries=0)
    cal = Calibrator(ctrl, _machine(), _one_element(),
                     encoder=enc, encoder_config=cfg)
    with pytest.raises(ToleranceViolation):
        cal.run()
    assert enc.reads == 1  # single attempt, no retry
