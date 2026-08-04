"""Smoke tests using the built-in simulator."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from calibrator import Calibrator, Element, MachineConfig, OutOfBoundsError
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


def _build_calibrator() -> Calibrator:
    ser = SimulatedGrblSerial()
    controller = GrblController(ser, wake_delay_seconds=0.0)
    return Calibrator(controller, _default_machine(), _default_elements())


def test_full_run_visits_all_four_elements_and_returns_home():
    cal = _build_calibrator()
    results = cal.run()
    assert len(results) == 4
    for r in results:
        assert abs(r.actual_x - r.target_x) < 1e-3
        assert abs(r.actual_y - r.target_y) < 1e-3


def test_rejects_target_outside_work_area():
    ser = SimulatedGrblSerial()
    controller = GrblController(ser, wake_delay_seconds=0.0)
    bad_elements = [Element("way-off", 100.0, 100.0, wait_for_operator=False)]
    cal = Calibrator(controller, _default_machine(), bad_elements)
    with pytest.raises(OutOfBoundsError):
        cal.run()


def test_rejects_negative_target():
    ser = SimulatedGrblSerial()
    controller = GrblController(ser, wake_delay_seconds=0.0)
    bad = [Element("under-zero", -1.0, 10.0, wait_for_operator=False)]
    cal = Calibrator(controller, _default_machine(), bad)
    with pytest.raises(OutOfBoundsError):
        cal.run()


def test_element_order_is_preserved():
    cal = _build_calibrator()
    results = cal.run()
    names = [r.element_name for r in results]
    assert names == ["front-left", "front-right", "back-right", "back-left"]


def test_simulator_final_position_is_origin_when_configured():
    cal = _build_calibrator()
    cal.run()
    status = cal.controller.query_status()
    assert abs(status.mpos_x) < 1e-3
    assert abs(status.mpos_y) < 1e-3
