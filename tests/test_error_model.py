"""Tests for the geometric error model (scale, squareness, offset) and its wiring into runs."""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

import pytest

from calibrator import Calibrator, Element, EncoderConfig, MachineConfig
from encoder import SimulatedEncoder
from error_model import DegenerateLayoutError, fit_error_model, t95
from grbl import GrblController
from simulator import SimulatedGrblSerial

CORNERS = [(10.0, 10.0), (49.0, 10.0), (49.0, 49.0), (10.0, 49.0)]


def _measure(enc: SimulatedEncoder, points):
    return [(r.x_mm, r.y_mm) for r in (enc.read(x, y) for x, y in points)]


def test_recovers_known_errors_exactly_without_noise():
    enc = SimulatedEncoder(
        noise_std_mm=0.0,
        scale_x_pct=0.3,
        scale_y_pct=-0.25,
        squareness_error_deg=0.1,
        drift_x_mm=0.05,
        drift_y_mm=-0.04,
    )
    m = fit_error_model(CORNERS, _measure(enc, CORNERS))
    assert m.scale_x_error_pct == pytest.approx(0.3, abs=1e-9)
    assert m.scale_y_error_pct == pytest.approx(-0.25, abs=1e-9)
    assert m.squareness_error_deg == pytest.approx(0.1, abs=1e-9)
    assert (m.offset_x_mm, m.offset_y_mm) == pytest.approx((0.05, -0.04), abs=1e-12)
    assert m.residual_rms_mm == pytest.approx(0.0, abs=1e-12)
    assert m.steps_per_mm_factor_x == pytest.approx(1 / 1.003)


def test_rotation_does_not_leak_into_scale_or_squareness():
    # Encoder mounted turned by 0.5 deg: a rigid rotation of a perfect machine.
    th = math.radians(0.5)
    meas = [
        (x * math.cos(th) - y * math.sin(th), x * math.sin(th) + y * math.cos(th))
        for x, y in CORNERS
    ]
    m = fit_error_model(CORNERS, meas)
    assert m.rotation_deg == pytest.approx(0.5, abs=1e-9)
    assert m.scale_x_error_pct == pytest.approx(0.0, abs=1e-9)
    assert m.squareness_error_deg == pytest.approx(0.0, abs=1e-9)


def test_squareness_sign_and_mm_per_100mm():
    enc = SimulatedEncoder(noise_std_mm=0.0, squareness_error_deg=-0.2)
    m = fit_error_model(CORNERS, _measure(enc, CORNERS))
    assert m.axis_angle_deg == pytest.approx(89.8, abs=1e-9)
    assert m.squareness_mm_per_100mm == pytest.approx(math.tan(math.radians(-0.2)) * 100)


def test_perfect_machine_is_reported_within_noise():
    enc = SimulatedEncoder(noise_std_mm=0.02, seed=42)
    m = fit_error_model(CORNERS, _measure(enc, CORNERS))
    assert m.dof == 2
    assert m.scale_x_significant is False
    assert m.scale_y_significant is False
    assert m.squareness_significant is False


def test_real_error_is_flagged_significant():
    enc = SimulatedEncoder(noise_std_mm=0.005, seed=1, scale_x_pct=0.4)
    m = fit_error_model(CORNERS, _measure(enc, CORNERS))
    assert m.scale_x_significant is True
    assert abs(m.scale_x_error_pct - 0.4) <= m.ci_scale_x_pct


def test_interval_coverage_is_close_to_95_percent():
    rng = random.Random(3)
    hits = 0
    trials = 400
    for _ in range(trials):
        true = rng.uniform(-0.5, 0.5)
        enc = SimulatedEncoder(noise_std_mm=0.01, seed=rng.randrange(2**31), scale_x_pct=true)
        m = fit_error_model(CORNERS, _measure(enc, CORNERS))
        hits += abs(m.scale_x_error_pct - true) <= m.ci_scale_x_pct
    assert 0.91 <= hits / trials <= 0.99


def test_three_points_fit_but_give_no_interval():
    pts = CORNERS[:3]
    m = fit_error_model(pts, _measure(SimulatedEncoder(noise_std_mm=0.01, seed=0), pts))
    assert m.dof == 0
    assert m.ci_scale_x_pct is None
    assert m.scale_x_significant is None


def test_known_sigma_gives_intervals_with_three_points():
    pts = CORNERS[:3]
    m = fit_error_model(
        pts, _measure(SimulatedEncoder(noise_std_mm=0.01, seed=0), pts), sigma_mm=0.01
    )
    assert m.noise_source == "known"
    # X and Y are correlated in this layout: Var(slope_x) = sigma^2 * Syy / (Sxx*Syy - Sxy^2)
    sxx, syy, sxy = 1014.0, 1014.0, 507.0
    expected = 1.96 * 0.01 * math.sqrt(syy / (sxx * syy - sxy * sxy)) * 100
    assert m.ci_scale_x_pct == pytest.approx(expected)


def test_known_sigma_interval_coverage():
    rng = random.Random(5)
    trials, hits, alarms = 400, 0, 0
    for _ in range(trials):
        true = rng.uniform(-0.5, 0.5)
        enc = SimulatedEncoder(noise_std_mm=0.02, seed=rng.randrange(2**31), scale_x_pct=true)
        m = fit_error_model(CORNERS, _measure(enc, CORNERS), sigma_mm=0.02)
        hits += abs(m.scale_x_error_pct - true) <= m.ci_scale_x_pct
        perfect = SimulatedEncoder(noise_std_mm=0.02, seed=rng.randrange(2**31))
        alarms += bool(
            fit_error_model(CORNERS, _measure(perfect, CORNERS), sigma_mm=0.02).scale_x_significant
        )
    assert 0.91 <= hits / trials <= 0.99
    assert alarms / trials <= 0.09


def test_bad_sigma_is_rejected():
    with pytest.raises(ValueError):
        fit_error_model(CORNERS, CORNERS, sigma_mm=0.0)


def test_repeatability_config_is_validated():
    from calibrator import ConfigError

    with pytest.raises(ConfigError):
        EncoderConfig(enabled=True, repeatability_mm=-0.01)


@pytest.mark.parametrize(
    "points",
    [
        [(10.0, 10.0), (49.0, 10.0)],  # too few
        [(10.0, 10.0), (20.0, 20.0), (30.0, 30.0), (40.0, 40.0)],  # on one line
        [(10.0, 10.0)] * 4,  # all the same point
    ],
)
def test_degenerate_layouts_are_rejected(points):
    with pytest.raises(DegenerateLayoutError):
        fit_error_model(points, points)


def test_t95_table():
    assert t95(2) == pytest.approx(4.303)
    assert t95(11) == pytest.approx(2.179)  # between rows -> the more conservative value
    assert t95(500) == pytest.approx(1.96)
    with pytest.raises(ValueError):
        t95(0)


def _run(enc, points) -> Calibrator:
    ctrl = GrblController(
        SimulatedGrblSerial(alarm_on_startup=True, work_offset=(5.0, 7.0, 0.0)),
        wake_delay_seconds=0.0,
    )
    machine = MachineConfig(59.0, 59.0, 500.0, 1500.0, 5.0)
    elements = [Element(f"p{i}", x, y, wait_for_operator=False) for i, (x, y) in enumerate(points)]
    cal = Calibrator(
        ctrl,
        machine,
        elements,
        encoder=enc,
        encoder_config=EncoderConfig(enabled=True, tolerance_mm=1.0),
    )
    cal.run()
    return cal


def test_run_report_includes_error_model():
    enc = SimulatedEncoder(noise_std_mm=0.0, scale_x_pct=0.2, drift_y_mm=0.03)
    em = _run(enc, CORNERS).summary_stats()["error_model"]
    assert em["scale_x_error_pct"] == pytest.approx(0.2, abs=1e-6)
    assert em["offset_at_work_zero_mm"]["y"] == pytest.approx(0.03, abs=1e-6)
    assert em["degrees_of_freedom"] == 2


def test_run_report_skips_model_for_collinear_points():
    stats = _run(
        SimulatedEncoder(noise_std_mm=0.01), [(10.0, 10.0), (20.0, 20.0), (30.0, 30.0)]
    ).summary_stats()
    assert "grbl_vs_encoder" in stats
    assert "error_model" not in stats


def test_cli_prints_error_model(tmp_path: Path, capsys):
    import calibrate  # scripts/ is put on sys.path below

    cfg = Path(calibrate.REPO_ROOT / "config" / "calibration.yaml").read_text()
    cfg = cfg.replace("scale_x_pct: 0.0", "scale_x_pct: 0.4").replace(
        "repeatability_mm: null", "repeatability_mm: 0.02"
    )  # default noise 0.02 mm, seed 42
    (tmp_path / "c.yaml").write_text(cfg)
    code = calibrate.main(
        [
            "--simulate",
            "--auto",
            "--config",
            str(tmp_path / "c.yaml"),
            "--output",
            str(tmp_path / "o.json"),
        ]
    )
    out = capsys.readouterr().out
    assert code == 0
    assert "multiply $100 by 0.99" in out
    assert "within noise, leave $101 as is" in out


def test_evaluation_script_smoke(tmp_path: Path):
    import evaluate_error_model as ev

    out = tmp_path / "eval.json"
    assert ev.main(["--trials", "20", "--json", str(out)]) == 0
    import json

    data = json.loads(out.read_text())
    rows = data["correction"]["grid_error_after_fix"]
    assert (
        rows["error model (new)"]["max_mm"]
        < rows["shift by mean delta (old)"]["max_mm"]
        < rows["no correction"]["max_mm"]
    )
    assert len(data["monte_carlo"]) == 9


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
