"""Measure how well the error model diagnoses and fixes a miscalibrated machine.

Everything runs through the real calibration sequence (Calibrator + GrblController)
against the built-in simulator, with a SimulatedEncoder that adds known machine
errors (wrong steps/mm, out-of-square axes, offset) plus gaussian noise.

Two experiments:

1. Correction on one machine. Calibrate on the 4 corners, then apply either
   (a) nothing, (b) the old heuristic: shift the work offset by the mean
   encoder delta, or (c) the fitted model: steps/mm factors + work offset.
   Each fix is judged on a 7 x 7 grid over the whole 59 x 59 mm area,
   i.e. on points the calibration never visited.
2. Monte Carlo over random machines: estimate error, 95% interval width and
   coverage, false alarms on a perfect machine, and how much a known encoder
   noise or a 3 x 3 layout helps.

Usage:
    python scripts/evaluate_error_model.py               # full run, ~10 s
    python scripts/evaluate_error_model.py --trials 50   # quick look
    python scripts/evaluate_error_model.py --json results/error_model_eval.json
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import random
import statistics
import sys
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from calibrator import Calibrator, Element, EncoderConfig, MachineConfig  # noqa: E402
from encoder import SimulatedEncoder  # noqa: E402
from grbl import GrblController  # noqa: E402
from simulator import SimulatedGrblSerial  # noqa: E402

WORK = 59.0
CORNERS = [(10.0, 10.0), (49.0, 10.0), (49.0, 49.0), (10.0, 49.0)]
GRID_3X3 = [(x, y) for y in (10.0, 29.5, 49.0) for x in (10.0, 29.5, 49.0)]
CHECK_GRID = [
    (x, y) for y in [i * WORK / 6 for i in range(7)] for x in [i * WORK / 6 for i in range(7)]
]
LAYOUTS = {"4 corners": CORNERS, "3x3 grid": GRID_3X3}


def calibrate(
    encoder: SimulatedEncoder, points: list[tuple[float, float]], sigma: float | None = None
) -> Calibrator:
    """One full calibration run on the simulator; returns the finished Calibrator."""
    machine = MachineConfig(WORK, WORK, 500.0, 1500.0, 5.0, return_to_origin=False)
    elements = [Element(f"p{i}", x, y, wait_for_operator=False) for i, (x, y) in enumerate(points)]
    ctrl = GrblController(SimulatedGrblSerial(alarm_on_startup=True), wake_delay_seconds=0.0)
    cal = Calibrator(
        ctrl,
        machine,
        elements,
        encoder=encoder,
        encoder_config=EncoderConfig(
            enabled=True, tolerance_mm=10.0, max_retries=0, repeatability_mm=sigma
        ),
    )
    cal.run()
    return cal


def grid_errors(enc: SimulatedEncoder) -> tuple[float, float]:
    """True (noise-free) position error over the whole work area: (mean, max) in mm."""
    errs = [
        math.hypot(*(t - c for t, c in zip(enc.true_position(x, y), (x, y), strict=True)))
        for x, y in CHECK_GRID
    ]
    return statistics.fmean(errs), max(errs)


def machine_like(enc: SimulatedEncoder, **changes) -> SimulatedEncoder:
    params: dict[str, Any] = {
        "noise_std_mm": 0.0,
        "drift_x_mm": enc.drift_x,
        "drift_y_mm": enc.drift_y,
        "scale_x_pct": enc.scale_x_pct,
        "scale_y_pct": enc.scale_y_pct,
        "squareness_error_deg": enc.squareness_error_deg,
        "seed": 0,
    }
    params.update(changes)
    return SimulatedEncoder(**params)


def correction_experiment(noise: float, seed: int) -> dict:
    truth = {
        "scale_x_pct": 0.30,
        "scale_y_pct": -0.25,
        "squareness_error_deg": 0.05,
        "drift_x_mm": 0.05,
        "drift_y_mm": -0.04,
    }
    enc = SimulatedEncoder(noise_std_mm=noise, seed=seed, **truth)
    cal = calibrate(enc, CORNERS)
    stats = cal.summary_stats()
    gve, model = stats["grbl_vs_encoder"], cal.error_model()

    # (b) old heuristic: treat the mean delta as an offset and shift G54 by it.
    offset_only = machine_like(
        enc, drift_x_mm=enc.drift_x - gve["x"]["mean"], drift_y_mm=enc.drift_y - gve["y"]["mean"]
    )
    # (c) fitted model: new steps/mm scales the travel, then shift G54 by the fitted offset.
    sx = (1 + enc.scale_x_pct / 100) * model.steps_per_mm_factor_x
    sy = (1 + enc.scale_y_pct / 100) * model.steps_per_mm_factor_y
    fitted = machine_like(
        enc,
        scale_x_pct=(sx - 1) * 100,
        scale_y_pct=(sy - 1) * 100,
        drift_x_mm=enc.drift_x - model.offset_x_mm,
        drift_y_mm=enc.drift_y - model.offset_y_mm,
    )

    rows = {}
    for name, m in (
        ("no correction", machine_like(enc)),
        ("shift by mean delta (old)", offset_only),
        ("error model (new)", fitted),
    ):
        mean_e, max_e = grid_errors(m)
        rows[name] = {"mean_mm": mean_e, "max_mm": max_e}
    return {
        "truth": truth,
        "noise_std_mm": noise,
        "estimated": {
            "scale_x_pct": model.scale_x_error_pct,
            "scale_y_pct": model.scale_y_error_pct,
            "squareness_deg": model.squareness_error_deg,
            "offset_mm": [model.offset_x_mm, model.offset_y_mm],
            "ci95": {
                "scale_x_pct": model.ci_scale_x_pct,
                "squareness_deg": model.ci_squareness_deg,
            },
        },
        "mean_delta_mm": [gve["x"]["mean"], gve["y"]["mean"]],
        "grid_error_after_fix": rows,
    }


def pct(values: list[float], q: float) -> float:
    s = sorted(values)
    return s[min(len(s) - 1, round(q * (len(s) - 1)))]


def monte_carlo(
    noise: float, layout: str, trials: int, rng: random.Random, known_sigma: bool = False
) -> dict:
    points = LAYOUTS[layout]
    sigma = noise if known_sigma else None
    scale_err, sq_err, ci_width, covered, false_alarm, fixed_max = [], [], [], 0, 0, []
    for _ in range(trials):
        truth = {
            "scale_x_pct": rng.uniform(-0.5, 0.5),
            "scale_y_pct": rng.uniform(-0.5, 0.5),
            "squareness_error_deg": rng.uniform(-0.2, 0.2),
            "drift_x_mm": rng.uniform(-0.1, 0.1),
            "drift_y_mm": rng.uniform(-0.1, 0.1),
        }
        enc = SimulatedEncoder(noise_std_mm=noise, seed=rng.randrange(2**31), **truth)
        model = calibrate(enc, points, sigma).error_model()
        scale_err.append(abs(model.scale_x_error_pct - truth["scale_x_pct"]))
        sq_err.append(abs(model.squareness_error_deg - truth["squareness_error_deg"]))
        ci_width.append(model.ci_scale_x_pct)
        covered += abs(model.scale_x_error_pct - truth["scale_x_pct"]) <= model.ci_scale_x_pct

        sx = (1 + truth["scale_x_pct"] / 100) * model.steps_per_mm_factor_x
        sy = (1 + truth["scale_y_pct"] / 100) * model.steps_per_mm_factor_y
        fixed_max.append(
            grid_errors(
                machine_like(
                    enc,
                    scale_x_pct=(sx - 1) * 100,
                    scale_y_pct=(sy - 1) * 100,
                    squareness_error_deg=0.0,  # isolate what the firmware fixes (scale + offset)
                    drift_x_mm=enc.drift_x - model.offset_x_mm,
                    drift_y_mm=enc.drift_y - model.offset_y_mm,
                )
            )[1]
        )

        perfect = SimulatedEncoder(noise_std_mm=noise, seed=rng.randrange(2**31))
        false_alarm += bool(calibrate(perfect, points, sigma).error_model().scale_x_significant)

    return {
        "layout": layout,
        "noise_known": known_sigma,
        "n_points": len(points),
        "noise_std_mm": noise,
        "trials": trials,
        "scale_abs_err_pct_median": statistics.median(scale_err),
        "scale_abs_err_pct_p95": pct(scale_err, 0.95),
        "squareness_abs_err_deg_p95": pct(sq_err, 0.95),
        "ci95_scale_pct_median": statistics.median(ci_width),
        "ci95_coverage": covered / trials,
        "false_alarm_rate_perfect_machine": false_alarm / trials,
        "max_grid_error_after_fix_mm_median": statistics.median(fixed_max),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--trials", type=int, default=2000, help="random machines per Monte Carlo cell"
    )
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--json", help="also write the results to this JSON file")
    args = parser.parse_args(argv)
    logging.disable(logging.CRITICAL)  # thousands of simulated runs; keep the output to the tables

    demo = correction_experiment(noise=0.01, seed=args.seed)
    print("1) one machine: X +0.30%, Y -0.25%, squareness +0.05 deg, offset (+0.05, -0.04) mm;")
    print("   encoder noise 0.01 mm; calibrated on 4 corners, judged on a 7x7 grid (mm)\n")
    print(
        f"   mean encoder delta: X {demo['mean_delta_mm'][0]:+.3f}  Y {demo['mean_delta_mm'][1]:+.3f}"
    )
    e = demo["estimated"]
    print(
        f"   model says: X {e['scale_x_pct']:+.3f}%  Y {e['scale_y_pct']:+.3f}%  "
        f"squareness {e['squareness_deg']:+.3f} deg  offset ({e['offset_mm'][0]:+.3f}, {e['offset_mm'][1]:+.3f})\n"
    )
    print(f"   {'fix':<28}{'mean error':>11}{'max error':>11}")
    for name, r in demo["grid_error_after_fix"].items():
        print(f"   {name:<28}{r['mean_mm']:>11.3f}{r['max_mm']:>11.3f}")

    rng = random.Random(args.seed)
    cells = [
        monte_carlo(noise, layout, args.trials, rng, known)
        for layout, known in (("4 corners", False), ("4 corners", True), ("3x3 grid", False))
        for noise in (0.005, 0.01, 0.02)
    ]
    print(
        f"\n2) {args.trials} random machines per row (scale +-0.5%, squareness +-0.2 deg, offset +-0.1 mm)\n"
    )
    print("   noise: 'fit' = estimated from residuals, 'known' = encoder.repeatability_mm set\n")
    print(
        f"   {'layout':<10}{'sigma':>6}{'noise':>7}{'scale err p95':>15}{'square err p95':>16}"
        f"{'scale CI':>11}{'CI coverage':>13}{'false alarm':>13}{'max err after fix':>19}"
    )
    for c in cells:
        print(
            f"   {c['layout']:<10}{'known' if c['noise_known'] else 'fit':>6}{c['noise_std_mm']:>7.3f}{c['scale_abs_err_pct_p95']:>14.3f}%"
            f"{c['squareness_abs_err_deg_p95']:>12.3f} deg"
            f"{'±':>4}{c['ci95_scale_pct_median']:.3f}%{c['ci95_coverage']:>13.1%}"
            f"{c['false_alarm_rate_perfect_machine']:>13.1%}{c['max_grid_error_after_fix_mm_median']:>16.3f} mm"
        )

    if args.json:
        out = Path(args.json)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(
            json.dumps({"seed": args.seed, "correction": demo, "monte_carlo": cells}, indent=2)
        )
        print(f"\n   wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
