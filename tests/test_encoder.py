"""Tests for the encoder module and closed-loop verification path."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from calibrator import Calibrator, Element, EncoderConfig, MachineConfig, ToleranceViolation
from encoder import SimulatedEncoder, check_tolerance
from grbl import GrblController
from simulator import SimulatedGrblSerial


def _default_machine() -> MachineConfig:
    return MachineConfig(
        work_area_x=59.0, work_area_y=59.0,
        feed_rate=500.0, travel_feed_rate=1500.0,
        safe_z=5.0,
        init_gcode=["G21", "G90"],
        home_first=True, return_to_origin=True,
    )


def _default_elements() -> list[Element]:
    return [
        Element("front-left",  10.0, 10.0, wait_for_operator=False),
        Element("front-right", 49.0, 10.0, wait_for_operator=False),
        Element("back-right",  49.0, 49.0, wait_for_operator=False),
        Element("back-left",   10.0, 49.0, wait_for_operator=False),
    ]


def test_simulated_encoder_produces_readings_near_hint():
    enc = SimulatedEncoder(noise_std_mm=0.01, seed=0)
    reading = enc.read(hint_x=10.0, hint_y=20.0)
    assert abs(reading.x_mm - 10.0) < 0.1
    assert abs(reading.y_mm - 20.0) < 0.1


def test_simulated_encoder_respects_drift():
    enc = SimulatedEncoder(noise_std_mm=0.0, drift_x_mm=0.3, drift_y_mm=-0.2, seed=0)
    r = enc.read(hint_x=25.0, hint_y=25.0)
    assert abs(r.x_mm - 25.3) < 1e-9
    assert abs(r.y_mm - 24.8) < 1e-9


def test_tolerance_check_pass_and_fail():
    from encoder import EncoderReading
    ok = check_tolerance(10.0, 10.0, EncoderReading(10.02, 9.99), tolerance_mm=0.05)
    assert ok.within_tolerance
    bad = check_tolerance(10.0, 10.0, EncoderReading(10.10, 9.90), tolerance_mm=0.05)
    assert not bad.within_tolerance


def test_calibrator_runs_with_encoder_and_records_measured_position():
    ser = SimulatedGrblSerial()
    ctrl = GrblController(ser, wake_delay_seconds=0.0)
    enc = SimulatedEncoder(noise_std_mm=0.005, seed=1)
    cfg = EncoderConfig(enabled=True, tolerance_mm=0.1, action_on_out_of_tolerance="warn")
    cal = Calibrator(ctrl, _default_machine(), _default_elements(),
                     encoder=enc, encoder_config=cfg)
    results = cal.run()
    assert len(results) == 4
    for r in results:
        assert r.encoder_x is not None
        assert r.encoder_y is not None
        assert r.within_tolerance is True


def test_abort_on_tolerance_violation():
    ser = SimulatedGrblSerial()
    ctrl = GrblController(ser, wake_delay_seconds=0.0)
    # Big drift guarantees the encoder disagrees with GRBL by well more than tolerance
    enc = SimulatedEncoder(noise_std_mm=0.0, drift_x_mm=1.0, drift_y_mm=0.0, seed=0)
    cfg = EncoderConfig(enabled=True, tolerance_mm=0.05, action_on_out_of_tolerance="abort")
    cal = Calibrator(ctrl, _default_machine(), _default_elements(),
                     encoder=enc, encoder_config=cfg)
    with pytest.raises(ToleranceViolation):
        cal.run()


def test_calibrator_without_encoder_leaves_fields_none():
    ser = SimulatedGrblSerial()
    ctrl = GrblController(ser, wake_delay_seconds=0.0)
    cal = Calibrator(ctrl, _default_machine(), _default_elements(),
                     encoder=None, encoder_config=EncoderConfig(enabled=False))
    results = cal.run()
    for r in results:
        assert r.encoder_x is None
        assert r.encoder_y is None
        assert r.within_tolerance is None
