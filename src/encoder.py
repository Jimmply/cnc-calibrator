"""External position encoder — closed-loop verification of the CNC.

GRBL is an open-loop stepper controller — it *commands* a position but has no
way to confirm the axis actually got there (missed steps, backlash, mechanical
slop). This module adds a second position source (an external encoder) that
independently measures the real X/Y after each move; the calibrator compares
the two and applies a configurable tolerance policy.

Supported encoder backends:
- SimulatedEncoder    : returns commanded position + gaussian noise (for tests)
- SerialEncoder       : reads a serial device that prints "X,Y\\n" per query

Add your own by implementing the Encoder Protocol.
"""

from __future__ import annotations

import logging
import math
import random
from dataclasses import dataclass
from typing import Protocol

logger = logging.getLogger(__name__)


@dataclass
class EncoderReading:
    x_mm: float
    y_mm: float

    def delta_from(self, target_x: float, target_y: float) -> tuple[float, float]:
        return self.x_mm - target_x, self.y_mm - target_y


class Encoder(Protocol):
    """Anything that can report an (X, Y) position in mm."""

    def read(self, hint_x: float = 0.0, hint_y: float = 0.0) -> EncoderReading:
        """Read current position. `hint_*` is the commanded position (used by simulators)."""
        ...

    def close(self) -> None: ...


class SimulatedEncoder:
    """Fake encoder — returns hint + gaussian noise, optionally with a systematic drift.

    Useful for tests and for demoing the closed-loop path without real hardware.
    """

    def __init__(self, noise_std_mm: float = 0.02, drift_x_mm: float = 0.0,
                 drift_y_mm: float = 0.0, seed: int | None = 42):
        self.noise_std = noise_std_mm
        self.drift_x = drift_x_mm
        self.drift_y = drift_y_mm
        self._rng = random.Random(seed)

    def read(self, hint_x: float = 0.0, hint_y: float = 0.0) -> EncoderReading:
        x = hint_x + self.drift_x + self._rng.gauss(0.0, self.noise_std)
        y = hint_y + self.drift_y + self._rng.gauss(0.0, self.noise_std)
        return EncoderReading(x_mm=x, y_mm=y)

    def close(self) -> None:
        pass


class SerialEncoder:
    """Reads X,Y position from a serial device.

    Protocol (line-based text):
        Host  -> device: ``?\\n``
        Device -> host:  ``X,Y\\n``    (millimetres, decimal, comma-separated)

    Adapt to your specific encoder (Renishaw / Heidenhain / Arduino QEI / etc.)
    by subclassing and overriding _query().
    """

    def __init__(self, port: str, baudrate: int = 9600, timeout: float = 2.0):
        import serial  # pyserial — only imported when a real encoder is used
        self._ser = serial.Serial(port, baudrate, timeout=timeout)
        logger.info("SerialEncoder attached at %s @ %d", port, baudrate)

    def _query(self) -> str:
        # Drop anything the device sent unprompted so we don't read a stale position.
        self._ser.reset_input_buffer()
        self._ser.write(b"?\n")
        return self._ser.readline().decode(errors="ignore").strip()

    def read(self, hint_x: float = 0.0, hint_y: float = 0.0) -> EncoderReading:
        raw = self._query()
        if not raw:
            raise EncoderProtocolError("no reply from encoder (timeout)")
        return parse_encoder_reply(raw)

    def close(self) -> None:
        self._ser.close()


class EncoderProtocolError(RuntimeError):
    pass


def parse_encoder_reply(raw: str) -> EncoderReading:
    """Parse an ``X,Y`` reply in mm. Rejects anything that isn't two finite numbers."""
    try:
        x_str, y_str = raw.split(",")
        x, y = float(x_str), float(y_str)
    except ValueError as exc:
        raise EncoderProtocolError(f"could not parse encoder reply {raw!r}") from exc
    if not (math.isfinite(x) and math.isfinite(y)):
        raise EncoderProtocolError(f"encoder reply is not a finite position: {raw!r}")
    return EncoderReading(x_mm=x, y_mm=y)


@dataclass
class ToleranceCheck:
    """Result of comparing commanded vs measured position against a tolerance."""

    commanded_x: float
    commanded_y: float
    measured_x: float
    measured_y: float
    tolerance_mm: float

    @property
    def delta_x(self) -> float:
        return self.measured_x - self.commanded_x

    @property
    def delta_y(self) -> float:
        return self.measured_y - self.commanded_y

    @property
    def within_tolerance(self) -> bool:
        return abs(self.delta_x) <= self.tolerance_mm and abs(self.delta_y) <= self.tolerance_mm


def check_tolerance(commanded_x: float, commanded_y: float, reading: EncoderReading,
                    tolerance_mm: float) -> ToleranceCheck:
    return ToleranceCheck(
        commanded_x=commanded_x,
        commanded_y=commanded_y,
        measured_x=reading.x_mm,
        measured_y=reading.y_mm,
        tolerance_mm=tolerance_mm,
    )
