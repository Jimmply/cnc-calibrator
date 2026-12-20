"""Tests for run-summary stats and CSV export."""

from __future__ import annotations

import csv
import json
from pathlib import Path

from calibrator import Calibrator, Element, EncoderConfig, MachineConfig
from encoder import SimulatedEncoder
from grbl import GrblController
from simulator import SimulatedGrblSerial


def _run(with_encoder: bool) -> Calibrator:
    ser = SimulatedGrblSerial()
    ctrl = GrblController(ser, wake_delay_seconds=0.0)
    machine = MachineConfig(
        work_area_x=59.0,
        work_area_y=59.0,
        feed_rate=500.0,
        travel_feed_rate=1500.0,
        safe_z=5.0,
        init_gcode=["G21", "G90"],
        home_first=True,
        return_to_origin=True,
    )
    elements = [
        Element("front-left", 10.0, 10.0, wait_for_operator=False),
        Element("front-right", 49.0, 10.0, wait_for_operator=False),
        Element("back-right", 49.0, 49.0, wait_for_operator=False),
        Element("back-left", 10.0, 49.0, wait_for_operator=False),
    ]
    encoder = SimulatedEncoder(noise_std_mm=0.01, seed=0) if with_encoder else None
    ec = EncoderConfig(enabled=with_encoder, tolerance_mm=0.1)
    cal = Calibrator(ctrl, machine, elements, encoder=encoder, encoder_config=ec)
    cal.run()
    return cal


def test_summary_stats_includes_target_vs_grbl():
    cal = _run(with_encoder=False)
    stats = cal.summary_stats()
    assert stats["n_elements"] == 4
    assert "target_vs_grbl" in stats
    assert "x" in stats["target_vs_grbl"]
    assert "grbl_vs_encoder" not in stats


def test_summary_stats_includes_encoder_deltas():
    cal = _run(with_encoder=True)
    stats = cal.summary_stats()
    assert "grbl_vs_encoder" in stats
    assert stats["grbl_vs_encoder"]["n_out_of_tolerance"] == 0
    # Small noise -> mean|abs| should be modest
    assert stats["grbl_vs_encoder"]["x"]["mean_abs"] < 0.05


def test_save_results_writes_json_and_csv(tmp_path: Path):
    cal = _run(with_encoder=True)
    out = tmp_path / "positions.json"
    cal.save_results(out)
    assert out.exists()
    csv_path = out.with_suffix(".csv")
    assert csv_path.exists()

    with open(out) as f:
        payload = json.load(f)
    assert payload["completed"] is True
    assert payload["n_calibrated"] == 4
    assert len(payload["elements"]) == 4
    assert payload["summary"]["n_elements"] == 4

    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 4
    assert "grbl_x" in rows[0] and "encoder_x" in rows[0]
    assert rows[0]["attempts"] == "1"


def test_csv_leaves_tolerance_blank_without_encoder(tmp_path: Path):
    cal = _run(with_encoder=False)
    out = tmp_path / "positions.json"
    cal.save_results(out)
    with open(out.with_suffix(".csv"), newline="") as f:
        rows = list(csv.DictReader(f))
    assert rows[0]["within_tolerance"] == ""
    assert rows[0]["encoder_x"] == ""


def test_summary_stats_reports_signed_mean_and_radial_error():
    # A constant drift should show up as a signed mean offset, not just mean|abs|.
    ser = SimulatedGrblSerial()
    ctrl = GrblController(ser, wake_delay_seconds=0.0)
    machine = MachineConfig(59.0, 59.0, 500.0, 1500.0, 5.0)
    elements = [
        Element("a", 10.0, 10.0, wait_for_operator=False),
        Element("b", 20.0, 20.0, wait_for_operator=False),
    ]
    enc = SimulatedEncoder(noise_std_mm=0.0, drift_x_mm=-0.03, drift_y_mm=0.04, seed=0)
    cal = Calibrator(
        ctrl,
        machine,
        elements,
        encoder=enc,
        encoder_config=EncoderConfig(enabled=True, tolerance_mm=0.1),
    )
    cal.run()
    gve = cal.summary_stats()["grbl_vs_encoder"]
    assert abs(gve["x"]["mean"] - (-0.03)) < 1e-9
    assert abs(gve["y"]["mean"] - 0.04) < 1e-9
    assert abs(gve["max_radial"] - 0.05) < 1e-9
