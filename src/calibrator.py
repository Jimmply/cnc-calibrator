"""4-element step-by-step calibration sequence with optional closed-loop encoder verification."""

from __future__ import annotations

import csv
import json
import logging
import statistics
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Callable

from encoder import Encoder, ToleranceCheck, check_tolerance
from grbl import GrblController

logger = logging.getLogger(__name__)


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
    feed_rate: float                 # mm/min for calibration moves
    travel_feed_rate: float          # mm/min for rapid travel
    safe_z: float                    # raise Z before every X/Y move
    init_gcode: list[str] = field(default_factory=lambda: ["G21", "G90"])
    home_first: bool = True
    return_to_origin: bool = True


@dataclass
class EncoderConfig:
    enabled: bool = False
    tolerance_mm: float = 0.05
    action_on_out_of_tolerance: str = "warn"   # "warn" | "abort" | "prompt"
    max_retries: int = 0                        # re-attempt the move this many times before applying the action


@dataclass
class CalibrationResult:
    element_name: str
    target_x: float
    target_y: float
    grbl_x: float                   # what GRBL reports as MPos
    grbl_y: float
    encoder_x: float | None         # what the external encoder measured (None if disabled)
    encoder_y: float | None
    within_tolerance: bool | None   # None if encoder disabled
    timestamp: str

    def to_dict(self) -> dict:
        return {
            "element": self.element_name,
            "target": {"x_mm": self.target_x, "y_mm": self.target_y},
            "grbl_reported": {"x_mm": self.grbl_x, "y_mm": self.grbl_y},
            "encoder_measured": (
                {"x_mm": self.encoder_x, "y_mm": self.encoder_y}
                if self.encoder_x is not None else None
            ),
            "delta_target_vs_grbl_mm": {
                "x": self.grbl_x - self.target_x,
                "y": self.grbl_y - self.target_y,
            },
            "delta_grbl_vs_encoder_mm": (
                {"x": self.encoder_x - self.grbl_x, "y": self.encoder_y - self.grbl_y}
                if self.encoder_x is not None else None
            ),
            "within_tolerance": self.within_tolerance,
            "timestamp": self.timestamp,
        }


class OutOfBoundsError(ValueError):
    pass


class ToleranceViolation(RuntimeError):
    """Raised when action_on_out_of_tolerance == 'abort' and encoder disagrees with GRBL."""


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
        for e in self.elements:
            if not (0.0 <= e.target_x_mm <= self.machine.work_area_x):
                raise OutOfBoundsError(f"{e.name}: X {e.target_x_mm} outside 0..{self.machine.work_area_x}")
            if not (0.0 <= e.target_y_mm <= self.machine.work_area_y):
                raise OutOfBoundsError(f"{e.name}: Y {e.target_y_mm} outside 0..{self.machine.work_area_y}")

    def initialize(self) -> None:
        self._validate_bounds()
        logger.info("initializing machine")
        self.controller.wake()
        self.controller.send_many(self.machine.init_gcode)
        if self.machine.home_first:
            self.controller.home()

    def run(self) -> list[CalibrationResult]:
        self.initialize()
        for i, element in enumerate(self.elements, start=1):
            logger.info("=== element %d/%d: %s ===", i, len(self.elements), element.name)
            self._calibrate_one(element)
        if self.machine.return_to_origin:
            logger.info("returning to origin")
            self._move_xy(0.0, 0.0, rapid=True)
        return self.results

    def _calibrate_one(self, element: Element) -> None:
        self.controller.send(f"G0 Z{self.machine.safe_z:.3f}")

        grbl_x, grbl_y, encoder_x, encoder_y, within_tol = self._move_and_verify(element)

        if element.fix_command:
            self.controller.send(element.fix_command)

        if element.wait_for_operator:
            self._prompt(
                f"'{element.name}' commanded=({grbl_x:.3f},{grbl_y:.3f}), "
                f"measured=({encoder_x if encoder_x is None else f'{encoder_x:.3f}'},"
                f"{encoder_y if encoder_y is None else f'{encoder_y:.3f}'}). "
                f"Fix the fixture, then press ENTER..."
            )

        self.results.append(CalibrationResult(
            element_name=element.name,
            target_x=element.target_x_mm,
            target_y=element.target_y_mm,
            grbl_x=grbl_x,
            grbl_y=grbl_y,
            encoder_x=encoder_x,
            encoder_y=encoder_y,
            within_tolerance=within_tol,
            timestamp=datetime.now().isoformat(timespec="seconds"),
        ))

    def _move_and_verify(self, element: Element) -> tuple[float, float, float | None, float | None, bool | None]:
        """Move to target; if encoder is enabled and disagrees, retry up to max_retries times."""
        attempts = 1 + max(0, self.encoder_config.max_retries)
        grbl_x = grbl_y = 0.0
        encoder_x: float | None = None
        encoder_y: float | None = None
        within_tol: bool | None = None

        for attempt in range(1, attempts + 1):
            self._move_xy(element.target_x_mm, element.target_y_mm, rapid=False)
            status = self.controller.wait_until_idle()
            grbl_x, grbl_y = status.mpos_x, status.mpos_y
            logger.info(
                "attempt %d/%d: GRBL (%.3f, %.3f); target (%.3f, %.3f); delta (%+.3f, %+.3f)",
                attempt, attempts, grbl_x, grbl_y, element.target_x_mm, element.target_y_mm,
                grbl_x - element.target_x_mm, grbl_y - element.target_y_mm,
            )

            if self.encoder is None or not self.encoder_config.enabled:
                break  # nothing to verify against

            reading = self.encoder.read(hint_x=grbl_x, hint_y=grbl_y)
            check = check_tolerance(grbl_x, grbl_y, reading, self.encoder_config.tolerance_mm)
            encoder_x, encoder_y, within_tol = reading.x_mm, reading.y_mm, check.within_tolerance
            self._log_tolerance(element, check)

            if check.within_tolerance:
                break
            if attempt < attempts:
                logger.warning("out of tolerance on attempt %d/%d — retrying", attempt, attempts)
            else:
                self._handle_tolerance_violation(element, check)

        return grbl_x, grbl_y, encoder_x, encoder_y, within_tol

    def _log_tolerance(self, element: Element, check: ToleranceCheck) -> None:
        tag = "OK" if check.within_tolerance else "OUT-OF-TOL"
        logger.info(
            "encoder %s: measured=(%.3f, %.3f) delta_vs_grbl=(%+.3f, %+.3f) tol=%.3fmm",
            tag, check.measured_x, check.measured_y, check.delta_x, check.delta_y, check.tolerance_mm,
        )

    def _handle_tolerance_violation(self, element: Element, check: ToleranceCheck) -> None:
        action = self.encoder_config.action_on_out_of_tolerance
        msg = (
            f"encoder disagrees with GRBL on '{element.name}' by "
            f"({check.delta_x:+.3f}, {check.delta_y:+.3f}) mm (tolerance {check.tolerance_mm} mm)"
        )
        if action == "warn":
            logger.warning(msg)
        elif action == "abort":
            logger.error(msg)
            raise ToleranceViolation(msg)
        elif action == "prompt":
            self._prompt(msg + " — press ENTER to accept and continue, or Ctrl+C to abort")
        else:
            logger.warning("unknown action_on_out_of_tolerance=%r, defaulting to warn", action)

    def _move_xy(self, x: float, y: float, rapid: bool) -> None:
        cmd = "G0" if rapid else "G1"
        feed = self.machine.travel_feed_rate if rapid else self.machine.feed_rate
        self.controller.send(f"{cmd} F{feed:.0f} X{x:.3f} Y{y:.3f}")

    def save_results(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = [r.to_dict() for r in self.results]
        with open(path, "w") as f:
            json.dump(payload, f, indent=2)
        logger.info("saved calibration positions -> %s", path)

        csv_path = path.with_suffix(".csv")
        with open(csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "element", "target_x", "target_y",
                "grbl_x", "grbl_y",
                "encoder_x", "encoder_y",
                "delta_target_vs_grbl_x", "delta_target_vs_grbl_y",
                "delta_grbl_vs_encoder_x", "delta_grbl_vs_encoder_y",
                "within_tolerance", "timestamp",
            ])
            for r in self.results:
                d = r.to_dict()
                enc = d.get("encoder_measured")
                enc_delta = d.get("delta_grbl_vs_encoder_mm")
                writer.writerow([
                    d["element"], d["target"]["x_mm"], d["target"]["y_mm"],
                    d["grbl_reported"]["x_mm"], d["grbl_reported"]["y_mm"],
                    enc["x_mm"] if enc else "",
                    enc["y_mm"] if enc else "",
                    d["delta_target_vs_grbl_mm"]["x"], d["delta_target_vs_grbl_mm"]["y"],
                    enc_delta["x"] if enc_delta else "",
                    enc_delta["y"] if enc_delta else "",
                    d["within_tolerance"],
                    d["timestamp"],
                ])
        logger.info("saved calibration positions (csv) -> %s", csv_path)

    def summary_stats(self) -> dict:
        """Aggregate per-axis stats across all elements — good sanity check after a run."""
        if not self.results:
            return {}

        def _stats(values: list[float]) -> dict:
            abs_vals = [abs(v) for v in values]
            return {
                "mean_abs": statistics.fmean(abs_vals),
                "max_abs": max(abs_vals),
                "std": statistics.pstdev(values) if len(values) > 1 else 0.0,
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
            enc_dx = [r.encoder_x - r.grbl_x for r in with_enc]
            enc_dy = [r.encoder_y - r.grbl_y for r in with_enc]
            out["grbl_vs_encoder"] = {
                "x": _stats(enc_dx),
                "y": _stats(enc_dy),
                "n_out_of_tolerance": sum(1 for r in with_enc if r.within_tolerance is False),
            }
        return out


def _default_prompt(msg: str) -> None:
    input(msg)
