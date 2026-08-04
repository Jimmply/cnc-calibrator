"""4-element step-by-step calibration sequence."""

from __future__ import annotations

import json
import logging
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Callable

from grbl import GrblController, MachineStatus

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
class CalibrationResult:
    element_name: str
    target_x: float
    target_y: float
    actual_x: float
    actual_y: float
    timestamp: str

    def to_dict(self) -> dict:
        return {
            "element": self.element_name,
            "target": {"x_mm": self.target_x, "y_mm": self.target_y},
            "actual": {"x_mm": self.actual_x, "y_mm": self.actual_y},
            "delta_mm": {"x": self.actual_x - self.target_x, "y": self.actual_y - self.target_y},
            "timestamp": self.timestamp,
        }


class OutOfBoundsError(ValueError):
    pass


class Calibrator:
    """Drives the 4-element sequence. Confirms each target is inside the work envelope."""

    def __init__(
        self,
        controller: GrblController,
        machine: MachineConfig,
        elements: list[Element],
        operator_prompt: Callable[[str], None] | None = None,
    ):
        self.controller = controller
        self.machine = machine
        self.elements = elements
        self._prompt = operator_prompt or _default_prompt
        self.results: list[CalibrationResult] = []

    def _validate_bounds(self) -> None:
        for e in self.elements:
            if not (0.0 <= e.target_x_mm <= self.machine.work_area_x):
                raise OutOfBoundsError(
                    f"{e.name}: X {e.target_x_mm} outside 0..{self.machine.work_area_x}"
                )
            if not (0.0 <= e.target_y_mm <= self.machine.work_area_y):
                raise OutOfBoundsError(
                    f"{e.name}: Y {e.target_y_mm} outside 0..{self.machine.work_area_y}"
                )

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
        # Safe Z raise BEFORE any X/Y motion
        self.controller.send(f"G0 Z{self.machine.safe_z:.3f}")
        self._move_xy(element.target_x_mm, element.target_y_mm, rapid=False)
        status = self.controller.wait_until_idle()

        actual_x, actual_y = status.mpos_x, status.mpos_y
        logger.info("reached (%.3f, %.3f); target was (%.3f, %.3f); delta=(%+.3f, %+.3f)",
                    actual_x, actual_y, element.target_x_mm, element.target_y_mm,
                    actual_x - element.target_x_mm, actual_y - element.target_y_mm)

        if element.fix_command:
            self.controller.send(element.fix_command)

        if element.wait_for_operator:
            self._prompt(f"'{element.name}' is at ({actual_x:.3f}, {actual_y:.3f}). "
                         f"Fix the fixture in place, then press ENTER to continue...")

        self.results.append(CalibrationResult(
            element_name=element.name,
            target_x=element.target_x_mm,
            target_y=element.target_y_mm,
            actual_x=actual_x,
            actual_y=actual_y,
            timestamp=datetime.now().isoformat(timespec="seconds"),
        ))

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


def _default_prompt(msg: str) -> None:
    input(msg)
