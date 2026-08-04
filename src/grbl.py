"""GRBL serial interface — send G-code, wait for OK, poll status."""

from __future__ import annotations

import logging
import re
import time
from dataclasses import dataclass
from typing import Protocol

logger = logging.getLogger(__name__)

STATUS_PATTERN = re.compile(
    r"<(?P<state>\w+)\|MPos:(?P<mx>[-\d.]+),(?P<my>[-\d.]+),(?P<mz>[-\d.]+)"
)


@dataclass
class MachineStatus:
    state: str          # "Idle" | "Run" | "Hold" | "Alarm" | "Home" | ...
    mpos_x: float
    mpos_y: float
    mpos_z: float

    @property
    def is_idle(self) -> bool:
        return self.state.lower() == "idle"

    @property
    def is_alarm(self) -> bool:
        return self.state.lower() == "alarm"


class SerialLike(Protocol):
    def write(self, data: bytes) -> int: ...
    def readline(self) -> bytes: ...
    def read_all(self) -> bytes: ...
    def close(self) -> None: ...
    @property
    def in_waiting(self) -> int: ...


class GrblController:
    """Minimal GRBL client. Send G-code line-by-line and wait for the `ok` reply."""

    def __init__(self, serial: SerialLike, wake_delay_seconds: float = 2.0):
        self._ser = serial
        self._wake_delay = wake_delay_seconds

    def wake(self) -> None:
        """GRBL wake sequence: soft-reset then flush the greeting."""
        logger.info("waking GRBL...")
        self._ser.write(b"\r\n\r\n")
        time.sleep(self._wake_delay)
        greeting = self._ser.read_all().decode(errors="ignore")
        logger.info("greeting: %s", greeting.strip())

    def send(self, gcode: str, wait_for_ok: bool = True) -> str:
        """Send a single G-code line. Returns the response line."""
        line = gcode.strip()
        logger.info(">>> %s", line)
        self._ser.write((line + "\n").encode())
        if not wait_for_ok:
            return ""
        response = self._ser.readline().decode(errors="ignore").strip()
        logger.info("<<< %s", response)
        if response.lower().startswith("error"):
            raise GrblError(f"GRBL rejected '{line}': {response}")
        return response

    def send_many(self, lines: list[str]) -> None:
        for line in lines:
            self.send(line)

    def query_status(self) -> MachineStatus:
        """Send `?` and parse the machine status report."""
        self._ser.write(b"?")
        raw = self._ser.readline().decode(errors="ignore").strip()
        match = STATUS_PATTERN.search(raw)
        if not match:
            raise GrblError(f"unparseable status: {raw!r}")
        return MachineStatus(
            state=match["state"],
            mpos_x=float(match["mx"]),
            mpos_y=float(match["my"]),
            mpos_z=float(match["mz"]),
        )

    def wait_until_idle(self, poll_interval: float = 0.2, timeout: float = 60.0) -> MachineStatus:
        """Poll `?` until state == Idle. Raises on timeout or Alarm."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self.query_status()
            if status.is_alarm:
                raise GrblError(f"machine in ALARM state: {status}")
            if status.is_idle:
                return status
            time.sleep(poll_interval)
        raise GrblError(f"timeout waiting for Idle after {timeout}s")

    def home(self) -> None:
        logger.info("homing (this will move the machine)...")
        self.send("$H")
        self.wait_until_idle(timeout=180.0)
        logger.info("home complete")

    def soft_reset(self) -> None:
        """Ctrl-X to GRBL — halts motion immediately."""
        logger.warning("soft-reset sent")
        self._ser.write(b"\x18")

    def close(self) -> None:
        self._ser.close()


class GrblError(RuntimeError):
    pass
