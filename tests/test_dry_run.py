"""Tests for the dry-run planner."""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from calibrator import Element, EncoderConfig, MachineConfig
from dry_run import plan


def _machine() -> MachineConfig:
    return MachineConfig(
        work_area_x=59.0, work_area_y=59.0,
        feed_rate=500.0, travel_feed_rate=1500.0, safe_z=5.0,
        init_gcode=["G21", "G90"], home_first=True, return_to_origin=True,
    )


def _elements() -> list[Element]:
    return [
        Element("front-left",  10.0, 10.0, wait_for_operator=True),
        Element("front-right", 49.0, 10.0, wait_for_operator=False, fix_command="M62 P0"),
    ]


def test_plan_starts_with_wake_and_init_gcode():
    lines = plan(_machine(), _elements())
    joined = "\n".join(lines)
    assert "# --- wake" in lines[0]
    assert "G21" in joined and "G90" in joined


def test_plan_includes_homing_when_configured():
    lines = plan(_machine(), _elements())
    assert "$H" in lines


def test_plan_covers_every_element():
    elements = _elements()
    lines = plan(_machine(), elements)
    for e in elements:
        assert any(e.name in line for line in lines)


def test_plan_moves_to_each_target_with_safe_z_first():
    lines = plan(_machine(), _elements())
    # Find the block for front-left and check the ordering of G0 Z then G1 X10 Y10
    joined = "\n".join(lines)
    fl_idx = joined.index("front-left")
    fr_idx = joined.index("front-right")
    fl_block = joined[fl_idx:fr_idx]
    # Safe-Z line must appear before the X/Y move
    z_pos = fl_block.index("G0 Z5.000")
    xy_pos = fl_block.index("X10.000 Y10.000")
    assert z_pos < xy_pos


def test_plan_includes_fix_command_when_set():
    lines = plan(_machine(), _elements())
    assert any("M62 P0" in line for line in lines)


def test_plan_notes_encoder_when_enabled():
    ec = EncoderConfig(enabled=True, tolerance_mm=0.05, max_retries=2)
    lines = plan(_machine(), _elements(), encoder_config=ec)
    assert any("encoder read" in line for line in lines)


def test_plan_returns_to_origin_when_configured():
    lines = plan(_machine(), _elements())
    assert any("X0.000 Y0.000" in line for line in lines)
