"""Calibrator behaviour that matters on a real GRBL: ordering, offsets, retries, validation."""

from __future__ import annotations

import pytest

from calibrator import (
    Calibrator,
    ConfigError,
    Element,
    EncoderConfig,
    MachineConfig,
    ToleranceViolation,
    _default_prompt,
)
from encoder import EncoderReading
from grbl import GrblController
from simulator import SimulatedGrblSerial


def _machine(**overrides) -> MachineConfig:
    kwargs = dict(
        work_area_x=59.0,
        work_area_y=59.0,
        feed_rate=500.0,
        travel_feed_rate=1500.0,
        safe_z=5.0,
        init_gcode=["G21", "G90"],
        home_first=True,
        return_to_origin=True,
    )
    kwargs.update(overrides)
    return MachineConfig(**kwargs)


def _elements() -> list[Element]:
    return [
        Element("front-left", 10.0, 10.0, wait_for_operator=False),
        Element("front-right", 49.0, 10.0, wait_for_operator=False),
    ]


class AlwaysOffEncoder:
    def __init__(self, delta: float = 1.0):
        self.delta = delta
        self.reads = 0

    def read(self, hint_x: float = 0.0, hint_y: float = 0.0) -> EncoderReading:
        self.reads += 1
        return EncoderReading(hint_x + self.delta, hint_y)

    def close(self) -> None:
        pass


def test_homes_before_init_gcode_when_grbl_boots_in_alarm_lock():
    # Real GRBL with homing enabled rejects G21/G90 with error:9 until $H.
    ser = SimulatedGrblSerial(alarm_on_startup=True)
    cal = Calibrator(GrblController(ser, wake_delay_seconds=0.0), _machine(), _elements())
    results = cal.run()
    assert len(results) == 2
    assert ser.history.index("$H") < ser.history.index("G21")


def test_positions_are_compared_in_work_coordinates():
    # With a work offset, MPos != commanded target. Comparing MPos to the target
    # would report a bogus 25 mm error; work coordinates must match exactly.
    ser = SimulatedGrblSerial(work_offset=(-25.0, -25.0, 0.0))
    cal = Calibrator(GrblController(ser, wake_delay_seconds=0.0), _machine(), _elements())
    for r in cal.run():
        assert r.grbl_x == pytest.approx(r.target_x)
        assert r.grbl_y == pytest.approx(r.target_y)


def test_retry_backs_off_and_reapproaches_instead_of_resending_same_move():
    ser = SimulatedGrblSerial()
    enc = AlwaysOffEncoder()
    cfg = EncoderConfig(
        enabled=True,
        tolerance_mm=0.05,
        action_on_out_of_tolerance="warn",
        max_retries=2,
        retry_backoff_mm=1.5,
    )
    cal = Calibrator(
        GrblController(ser, wake_delay_seconds=0.0),
        _machine(return_to_origin=False),
        [Element("p", 10.0, 20.0, wait_for_operator=False)],
        encoder=enc,
        encoder_config=cfg,
    )
    results = cal.run()
    moves = [h for h in ser.history if h.startswith("G1")]
    assert moves == [
        "G1 F500 X10.000 Y20.000",
        "G1 F500 X8.500 Y18.500",
        "G1 F500 X10.000 Y20.000",
        "G1 F500 X8.500 Y18.500",
        "G1 F500 X10.000 Y20.000",
    ]
    assert enc.reads == 3
    assert results[0].attempts == 3
    assert results[0].within_tolerance is False


def test_backoff_never_leaves_the_work_area():
    ser = SimulatedGrblSerial()
    cfg = EncoderConfig(enabled=True, tolerance_mm=0.05, max_retries=1, retry_backoff_mm=5.0)
    cal = Calibrator(
        GrblController(ser, wake_delay_seconds=0.0),
        _machine(return_to_origin=False),
        [Element("corner", 0.0, 2.0, wait_for_operator=False)],
        encoder=AlwaysOffEncoder(),
        encoder_config=cfg,
    )
    cal.run()
    assert "G1 F500 X0.000 Y0.000" in ser.history


def test_return_to_origin_raises_z_and_uses_travel_feed():
    ser = SimulatedGrblSerial()
    cal = Calibrator(GrblController(ser, wake_delay_seconds=0.0), _machine(), _elements())
    cal.run()
    tail = ser.history[-3:]
    assert tail[0] == "G0 Z5.000"
    assert tail[1] == "G1 F1500 X0.000 Y0.000"
    assert tail[2].startswith("G4")


def test_abort_stops_before_later_elements_and_keeps_earlier_results():
    class OffOnSecond(AlwaysOffEncoder):
        def read(self, hint_x=0.0, hint_y=0.0):
            self.reads += 1
            return EncoderReading(hint_x + (1.0 if self.reads >= 2 else 0.0), hint_y)

    cfg = EncoderConfig(enabled=True, tolerance_mm=0.05, action_on_out_of_tolerance="abort")
    cal = Calibrator(
        GrblController(SimulatedGrblSerial(), wake_delay_seconds=0.0),
        _machine(),
        _elements(),
        encoder=OffOnSecond(),
        encoder_config=cfg,
    )
    with pytest.raises(ToleranceViolation):
        cal.run()
    report = cal.report(completed=False, error="aborted")
    assert report["n_calibrated"] == 1
    assert report["elements"][0]["element"] == "front-left"
    assert report["completed"] is False


def test_operator_prompt_has_no_none_placeholders_without_encoder():
    prompts: list[str] = []
    elements = [Element("front-left", 10.0, 10.0, wait_for_operator=True)]
    cal = Calibrator(
        GrblController(SimulatedGrblSerial(), wake_delay_seconds=0.0),
        _machine(),
        elements,
        operator_prompt=prompts.append,
    )
    cal.run()
    assert len(prompts) == 1
    assert "None" not in prompts[0]


def test_default_prompt_gives_clear_error_when_stdin_closed(monkeypatch):
    def _eof(_msg):
        raise EOFError

    monkeypatch.setattr("builtins.input", _eof)
    with pytest.raises(RuntimeError, match="--auto"):
        _default_prompt("press ENTER")


@pytest.mark.parametrize(
    "kwargs",
    [
        {"action_on_out_of_tolerance": "abrot"},  # typo used to silently become "warn"
        {"tolerance_mm": 0.0},
        {"tolerance_mm": -0.1},
        {"max_retries": -1},
        {"retry_backoff_mm": -1.0},
    ],
)
def test_encoder_config_rejects_bad_values(kwargs):
    with pytest.raises(ConfigError):
        EncoderConfig(enabled=True, **kwargs)


@pytest.mark.parametrize(
    "field,value",
    [
        ("feed_rate", 0.0),
        ("travel_feed_rate", -5.0),
        ("work_area_x", 0.0),
        ("safe_z", float("nan")),
    ],
)
def test_machine_config_rejects_bad_values(field, value):
    with pytest.raises(ConfigError):
        _machine(**{field: value})


def test_duplicate_element_names_rejected_before_motion():
    ser = SimulatedGrblSerial()
    elements = [
        Element("a", 1.0, 1.0, wait_for_operator=False),
        Element("a", 2.0, 2.0, wait_for_operator=False),
    ]
    cal = Calibrator(GrblController(ser, wake_delay_seconds=0.0), _machine(), elements)
    with pytest.raises(ConfigError):
        cal.run()
    assert ser.history == []
