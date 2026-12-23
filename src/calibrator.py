"""4-element step-by-step calibration sequence with optional closed-loop encoder verification."""

from __future__ import annotations

import csv
import json
import logging
import math
import statistics
from collections.abc import Callable
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path

from encoder import Encoder, ToleranceCheck, check_tolerance
from error_model import DegenerateLayoutError, fit_error_model
from grbl import GrblController

logger = logging.getLogger(__name__)

TOLERANCE_ACTIONS = ("warn", "abort", "prompt")


class ConfigError(ValueError):
    """A calibration setting is missing or makes no physical sense."""


@dataclass
class Element:
    name: str
    target_x_mm: float
    target_y_mm: float
    wait_for_operator: bool = True
    fix_command: str | None = None


@dataclass
class MachineConfig:
    work_area_x: float
    work_area_y: float
    feed_rate: float  # mm/min for calibration moves
    travel_feed_rate: float  # mm/min for rapid travel
    safe_z: float  # raise Z before every X/Y move
    init_gcode: list[str] = field(default_factory=lambda: ["G21", "G90"])
    home_first: bool = True
    return_to_origin: bool = True

    def __post_init__(self) -> None:
        for name in ("work_area_x", "work_area_y", "feed_rate", "travel_feed_rate"):
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and math.isfinite(value) and value > 0):
                raise ConfigError(f"machine.{name} must be a positive number, got {value!r}")
        if not math.isfinite(self.safe_z):
            raise ConfigError(f"machine.safe_z must be a finite number, got {self.safe_z!r}")


@dataclass
class EncoderConfig:
    enabled: bool = False
    tolerance_mm: float = 0.05
    action_on_out_of_tolerance: str = "warn"  # "warn" | "abort" | "prompt"
    max_retries: int = 0  # re-approach this many times before applying the action
    retry_backoff_mm: float = 1.0  # how far to back off before each re-approach
    repeatability_mm: float | None = (
        None  # encoder noise (1 sigma); sharpens the error model's intervals
    )

    def __post_init__(self) -> None:
        # A typo such as "abrot" used to fall through to "warn" at the moment of the
        # violation, quietly turning an abort policy into a warning. Fail up front instead.
        if self.action_on_out_of_tolerance not in TOLERANCE_ACTIONS:
            raise ConfigError(
                f"encoder.action_on_out_of_tolerance must be one of {TOLERANCE_ACTIONS}, "
                f"got {self.action_on_out_of_tolerance!r}"
            )
        if not (math.isfinite(self.tolerance_mm) and self.tolerance_mm > 0):
            raise ConfigError(f"encoder.tolerance_mm must be positive, got {self.tolerance_mm!r}")
        if self.max_retries < 0:
            raise ConfigError(f"encoder.max_retries must be >= 0, got {self.max_retries!r}")
        if not (math.isfinite(self.retry_backoff_mm) and self.retry_backoff_mm >= 0):
            raise ConfigError(
                f"encoder.retry_backoff_mm must be >= 0, got {self.retry_backoff_mm!r}"
            )
        if self.repeatability_mm is not None and not (
            math.isfinite(self.repeatability_mm) and self.repeatability_mm > 0
        ):
            raise ConfigError(
                f"encoder.repeatability_mm must be positive, got {self.repeatability_mm!r}"
            )


# --- G-code formatting, shared with the dry-run planner so the two can't drift ---


def fmt_feed(feed: float) -> str:
    return f"{feed:.1f}".rstrip("0").rstrip(".")


def gcode_safe_z(machine: MachineConfig) -> str:
    return f"G0 Z{machine.safe_z:.3f}"


def gcode_move_xy(machine: MachineConfig, x: float, y: float, travel: bool) -> str:
    # GRBL ignores F on G0 (rapids always run at the $110/$111 max rate), so a
    # "G0 F1500" would never honour travel_feed_rate. Both kinds of move are
    # therefore G1: slow for calibration, travel_feed_rate between points.
    feed = machine.travel_feed_rate if travel else machine.feed_rate
    return f"G1 F{fmt_feed(feed)} X{x:.3f} Y{y:.3f}"


def backoff_point(element: Element, backoff_mm: float) -> tuple[float, float]:
    """Point to retreat to before re-approaching a target, kept inside the work area."""
    return max(0.0, element.target_x_mm - backoff_mm), max(0.0, element.target_y_mm - backoff_mm)


@dataclass
class CalibrationResult:
    element_name: str
    target_x: float
    target_y: float
    grbl_x: float  # what GRBL reports, in work coordinates
    grbl_y: float
    encoder_x: float | None  # what the external encoder measured (None if disabled)
    encoder_y: float | None
    within_tolerance: bool | None  # None if encoder disabled
    timestamp: str
    attempts: int = 1  # moves needed (1 + retries used)

    def to_dict(self) -> dict:
        return {
            "element": self.element_name,
            "target": {"x_mm": self.target_x, "y_mm": self.target_y},
            "grbl_reported": {"x_mm": self.grbl_x, "y_mm": self.grbl_y},
            "encoder_measured": (
                {"x_mm": self.encoder_x, "y_mm": self.encoder_y}
                if self.encoder_x is not None
                else None
            ),
            "delta_target_vs_grbl_mm": {
                "x": self.grbl_x - self.target_x,
                "y": self.grbl_y - self.target_y,
            },
            "delta_grbl_vs_encoder_mm": (
                {"x": self.encoder_x - self.grbl_x, "y": self.encoder_y - self.grbl_y}
                if self.encoder_x is not None and self.encoder_y is not None
                else None
            ),
            "within_tolerance": self.within_tolerance,
            "attempts": self.attempts,
            "timestamp": self.timestamp,
        }


class OutOfBoundsError(ValueError):
    pass


class ToleranceViolation(RuntimeError):
    """Raised when action_on_out_of_tolerance == 'abort' and encoder disagrees with GRBL."""


def validate_elements(machine: MachineConfig, elements: list[Element]) -> None:
    """Check every target against the work envelope before ANY motion."""
    if not elements:
        raise ConfigError("no calibration elements configured")
    names = [e.name for e in elements]
    if len(set(names)) != len(names):
        raise ConfigError(f"element names must be unique, got {names}")
    for e in elements:
        if not (0.0 <= e.target_x_mm <= machine.work_area_x):
            raise OutOfBoundsError(f"{e.name}: X {e.target_x_mm} outside 0..{machine.work_area_x}")
        if not (0.0 <= e.target_y_mm <= machine.work_area_y):
            raise OutOfBoundsError(f"{e.name}: Y {e.target_y_mm} outside 0..{machine.work_area_y}")


class Calibrator:
    """Drives the 4-element sequence, optionally verifying every position with an external encoder."""

    def __init__(
        self,
        controller: GrblController,
        machine: MachineConfig,
        elements: list[Element],
        encoder: Encoder | None = None,
        encoder_config: EncoderConfig | None = None,
        operator_prompt: Callable[[str], None] | None = None,
    ):
        self.controller = controller
        self.machine = machine
        self.elements = elements
        self.encoder = encoder
        self.encoder_config = encoder_config or EncoderConfig()
        self._prompt = operator_prompt or _default_prompt
        self.results: list[CalibrationResult] = []

    def _validate_bounds(self) -> None:
        validate_elements(self.machine, self.elements)

    def initialize(self) -> None:
        self._validate_bounds()
        logger.info("initializing machine")
        self.controller.wake()
        # Home BEFORE the init G-code: a GRBL with homing enabled boots in the
        # alarm lock and rejects every G-code line (error:9) until $H.
        if self.machine.home_first:
            self.controller.home()
        self.controller.send_many(self.machine.init_gcode)
        self.controller.refresh_work_offset()

    def run(self) -> list[CalibrationResult]:
        self.initialize()
        for i, element in enumerate(self.elements, start=1):
            logger.info("=== element %d/%d: %s ===", i, len(self.elements), element.name)
            self._calibrate_one(element)
        if self.machine.return_to_origin:
            logger.info("returning to origin")
            self.controller.send(gcode_safe_z(self.machine))
            self.controller.send(gcode_move_xy(self.machine, 0.0, 0.0, travel=True))
            self.controller.wait_for_motion_complete()
        return self.results

    def _calibrate_one(self, element: Element) -> None:
        self.controller.send(gcode_safe_z(self.machine))

        grbl_x, grbl_y, encoder_x, encoder_y, within_tol, attempts = self._move_and_verify(element)

        if element.fix_command:
            self.controller.send(element.fix_command)

        if element.wait_for_operator:
            measured = (
                f"measured=({encoder_x:.3f},{encoder_y:.3f}), " if encoder_x is not None else ""
            )
            self._prompt(
                f"'{element.name}' at ({grbl_x:.3f},{grbl_y:.3f}), {measured}"
                f"fix the fixture, then press ENTER..."
            )

        self.results.append(
            CalibrationResult(
                element_name=element.name,
                target_x=element.target_x_mm,
                target_y=element.target_y_mm,
                grbl_x=grbl_x,
                grbl_y=grbl_y,
                encoder_x=encoder_x,
                encoder_y=encoder_y,
                within_tolerance=within_tol,
                timestamp=datetime.now(timezone.utc).isoformat(timespec="seconds"),
                attempts=attempts,
            )
        )

    def _move_and_verify(
        self,
        element: Element,
    ) -> tuple[float, float, float | None, float | None, bool | None, int]:
        """Move to target; if the encoder disagrees, back off and re-approach up to max_retries times.

        Re-sending the same absolute G1 would do nothing on real GRBL (it believes
        it is already there), so each retry first retreats by retry_backoff_mm and
        then approaches the target again from the same side, which also takes
        backlash out of the measurement.
        """
        attempts = 1 + self.encoder_config.max_retries
        grbl_x = grbl_y = 0.0
        encoder_x: float | None = None
        encoder_y: float | None = None
        within_tol: bool | None = None
        verify = self.encoder is not None and self.encoder_config.enabled

        for attempt in range(1, attempts + 1):
            if attempt > 1:
                bx, by = backoff_point(element, self.encoder_config.retry_backoff_mm)
                self.controller.send(gcode_move_xy(self.machine, bx, by, travel=False))
            self.controller.send(
                gcode_move_xy(self.machine, element.target_x_mm, element.target_y_mm, travel=False)
            )
            status = self.controller.wait_for_motion_complete()
            grbl_x, grbl_y = status.work_x, status.work_y
            logger.info(
                "attempt %d/%d: GRBL (%.3f, %.3f); target (%.3f, %.3f); delta (%+.3f, %+.3f)",
                attempt,
                attempts,
                grbl_x,
                grbl_y,
                element.target_x_mm,
                element.target_y_mm,
                grbl_x - element.target_x_mm,
                grbl_y - element.target_y_mm,
            )

            if not verify:
                return grbl_x, grbl_y, None, None, None, attempt

            assert self.encoder is not None  # noqa: S101  # verify is only true with an encoder
            reading = self.encoder.read(hint_x=grbl_x, hint_y=grbl_y)
            check = check_tolerance(grbl_x, grbl_y, reading, self.encoder_config.tolerance_mm)
            encoder_x, encoder_y, within_tol = reading.x_mm, reading.y_mm, check.within_tolerance
            self._log_tolerance(check)

            if check.within_tolerance:
                return grbl_x, grbl_y, encoder_x, encoder_y, within_tol, attempt
            if attempt < attempts:
                logger.warning(
                    "out of tolerance on attempt %d/%d, backing off and retrying", attempt, attempts
                )

        self._handle_tolerance_violation(element, check)
        return grbl_x, grbl_y, encoder_x, encoder_y, within_tol, attempts

    def _log_tolerance(self, check: ToleranceCheck) -> None:
        tag = "OK" if check.within_tolerance else "OUT-OF-TOL"
        logger.info(
            "encoder %s: measured=(%.3f, %.3f) delta_vs_grbl=(%+.3f, %+.3f) tol=%.3fmm",
            tag,
            check.measured_x,
            check.measured_y,
            check.delta_x,
            check.delta_y,
            check.tolerance_mm,
        )

    def _handle_tolerance_violation(self, element: Element, check: ToleranceCheck) -> None:
        action = self.encoder_config.action_on_out_of_tolerance
        msg = (
            f"encoder disagrees with GRBL on '{element.name}' by "
            f"({check.delta_x:+.3f}, {check.delta_y:+.3f}) mm (tolerance {check.tolerance_mm} mm)"
        )
        if action == "abort":
            logger.error(msg)
            raise ToleranceViolation(msg)
        if action == "prompt":
            self._prompt(msg + ": press ENTER to accept and continue, or Ctrl+C to abort")
        else:
            logger.warning(msg)

    def report(self, completed: bool = True, error: str | None = None) -> dict:
        return {
            "completed": completed,
            "error": error,
            "n_planned": len(self.elements),
            "n_calibrated": len(self.results),
            "elements": [r.to_dict() for r in self.results],
            "summary": self.summary_stats(),
        }

    def save_results(self, path: Path, completed: bool = True, error: str | None = None) -> None:
        """Write the JSON report and a flat CSV next to it (same name, .csv)."""
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w") as f:
            json.dump(self.report(completed=completed, error=error), f, indent=2)
        logger.info("saved calibration report -> %s", path)

        csv_path = path.with_suffix(".csv")
        with open(csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "element",
                    "target_x",
                    "target_y",
                    "grbl_x",
                    "grbl_y",
                    "encoder_x",
                    "encoder_y",
                    "delta_target_vs_grbl_x",
                    "delta_target_vs_grbl_y",
                    "delta_grbl_vs_encoder_x",
                    "delta_grbl_vs_encoder_y",
                    "within_tolerance",
                    "attempts",
                    "timestamp",
                ]
            )
            for r in self.results:
                d = r.to_dict()
                enc = d["encoder_measured"]
                enc_delta = d["delta_grbl_vs_encoder_mm"]
                writer.writerow(
                    [
                        d["element"],
                        d["target"]["x_mm"],
                        d["target"]["y_mm"],
                        d["grbl_reported"]["x_mm"],
                        d["grbl_reported"]["y_mm"],
                        enc["x_mm"] if enc else "",
                        enc["y_mm"] if enc else "",
                        d["delta_target_vs_grbl_mm"]["x"],
                        d["delta_target_vs_grbl_mm"]["y"],
                        enc_delta["x"] if enc_delta else "",
                        enc_delta["y"] if enc_delta else "",
                        "" if d["within_tolerance"] is None else d["within_tolerance"],
                        d["attempts"],
                        d["timestamp"],
                    ]
                )
        logger.info("saved calibration positions (csv) -> %s", csv_path)

    def summary_stats(self) -> dict:
        """Aggregate per-axis stats across all elements — good sanity check after a run."""
        if not self.results:
            return {}

        def _stats(values: list[float]) -> dict:
            abs_vals = [abs(v) for v in values]
            return {
                "mean": statistics.fmean(values),  # signed: a systematic offset shows here
                "mean_abs": statistics.fmean(abs_vals),
                "max_abs": max(abs_vals),
                "std": statistics.stdev(values) if len(values) > 1 else 0.0,  # sample std
            }

        target_grbl_dx = [r.grbl_x - r.target_x for r in self.results]
        target_grbl_dy = [r.grbl_y - r.target_y for r in self.results]
        out = {
            "n_elements": len(self.results),
            "target_vs_grbl": {
                "x": _stats(target_grbl_dx),
                "y": _stats(target_grbl_dy),
            },
        }
        with_enc = [r for r in self.results if r.encoder_x is not None]
        if with_enc:
            enc_dx = [r.encoder_x - r.grbl_x for r in with_enc if r.encoder_x is not None]
            enc_dy = [r.encoder_y - r.grbl_y for r in with_enc if r.encoder_y is not None]
            out["grbl_vs_encoder"] = {
                "x": _stats(enc_dx),
                "y": _stats(enc_dy),
                "max_radial": max(
                    math.hypot(dx, dy) for dx, dy in zip(enc_dx, enc_dy, strict=True)
                ),
                "n_out_of_tolerance": sum(1 for r in with_enc if r.within_tolerance is False),
                "n_retried": sum(1 for r in with_enc if r.attempts > 1),
            }
            model = self.error_model()
            if model is not None:
                out["error_model"] = model.to_dict()
        return out

    def error_model(self):
        """Fit scale / squareness / offset from the encoder readings, or None if it can't be fitted."""
        with_enc = [r for r in self.results if r.encoder_x is not None]
        try:
            return fit_error_model(
                [(r.grbl_x, r.grbl_y) for r in with_enc],
                [(r.encoder_x, r.encoder_y) for r in with_enc],
                sigma_mm=self.encoder_config.repeatability_mm,
            )
        except DegenerateLayoutError as exc:
            logger.info("error model not fitted: %s", exc)
            return None


def _default_prompt(msg: str) -> None:
    try:
        input(msg)
    except EOFError as exc:  # stdin closed (CI, pipes): don't hang or crash with a bare traceback
        raise RuntimeError(
            "operator confirmation needed but stdin is closed; run with --auto to skip prompts"
        ) from exc
