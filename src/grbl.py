"""GRBL serial interface — send G-code, wait for the reply, poll status."""

from __future__ import annotations

import logging
import re
import time
from dataclasses import dataclass
from typing import Protocol

logger = logging.getLogger(__name__)

# GRBL 1.1 status report, e.g.
#   <Idle|MPos:10.000,20.000,5.000|FS:0,0|WCO:0.000,0.000,0.000>
#   <Hold:0|WPos:1.000,2.000,3.000|FS:0,0>
# The state can carry a sub-state ("Hold:0", "Door:1"), and the position is
# either MPos (machine) or WPos (work) depending on the $10 setting.
_STATE_PATTERN = re.compile(r"^<(?P<state>[A-Za-z]+)(?::\d+)?\|")
_POS_PATTERN = re.compile(r"(?P<kind>MPos|WPos):(?P<x>-?[\d.]+),(?P<y>-?[\d.]+),(?P<z>-?[\d.]+)")
_WCO_PATTERN = re.compile(r"WCO:(?P<x>-?[\d.]+),(?P<y>-?[\d.]+),(?P<z>-?[\d.]+)")

# GRBL only sends WCO every 10 (idle) to 30 (busy) status reports, so this
# many consecutive queries is guaranteed to include one.
_WCO_REFRESH_QUERIES = 32

DEFAULT_COMMAND_TIMEOUT = 10.0  # seconds to wait for `ok` on an ordinary line
HOMING_TIMEOUT = 180.0
MOTION_TIMEOUT = 60.0


@dataclass
class MachineStatus:
    state: str  # "Idle" | "Run" | "Hold" | "Alarm" | "Home" | "Door" | ...
    mpos_x: float  # machine coordinates
    mpos_y: float
    mpos_z: float
    wco_x: float = 0.0  # work coordinate offset (MPos - WPos)
    wco_y: float = 0.0
    wco_z: float = 0.0

    @property
    def work_x(self) -> float:
        """X in work coordinates, i.e. the same frame the G0/G1 targets are written in."""
        return self.mpos_x - self.wco_x

    @property
    def work_y(self) -> float:
        return self.mpos_y - self.wco_y

    @property
    def work_z(self) -> float:
        return self.mpos_z - self.wco_z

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


class GrblError(RuntimeError):
    pass


class GrblController:
    """Minimal GRBL client. Sends G-code line by line and waits for each `ok`."""

    def __init__(
        self,
        serial: SerialLike,
        wake_delay_seconds: float = 2.0,
        command_timeout: float = DEFAULT_COMMAND_TIMEOUT,
    ):
        self._ser = serial
        self._wake_delay = wake_delay_seconds
        self._command_timeout = command_timeout
        self._wco = (0.0, 0.0, 0.0)
        self._wco_seen = False

    def wake(self) -> None:
        """Wake GRBL with a couple of newlines, wait for it to boot, flush the greeting."""
        logger.info("waking GRBL...")
        self._ser.write(b"\r\n\r\n")
        time.sleep(self._wake_delay)
        greeting = self._ser.read_all().decode(errors="ignore")
        logger.info("greeting: %s", greeting.strip())

    def _readline(self) -> str:
        return self._ser.readline().decode(errors="ignore").strip()

    def send(self, gcode: str, timeout: float | None = None) -> str:
        """Send one G-code line and block until GRBL answers `ok`.

        GRBL can interleave informational lines (``[MSG:...]``, ``[GC:...]``,
        a startup banner) before the reply, so those are skipped. ``error:N``
        and ``ALARM:N`` raise. If no reply arrives before the timeout the line
        is treated as failed rather than silently accepted.
        """
        line = gcode.strip()
        logger.info(">>> %s", line)
        self._ser.write((line + "\n").encode())

        deadline = time.monotonic() + (self._command_timeout if timeout is None else timeout)
        while True:
            response = self._readline()
            if response:
                logger.info("<<< %s", response)
                lowered = response.lower()
                if lowered == "ok":
                    return response
                if lowered.startswith("error"):
                    raise GrblError(f"GRBL rejected '{line}': {response}")
                if lowered.startswith("alarm"):
                    raise GrblError(f"GRBL raised an alarm on '{line}': {response}")
                # anything else is informational; keep waiting for ok/error
            if time.monotonic() >= deadline:
                raise GrblError(f"no reply from GRBL to '{line}' (timeout)")

    def send_many(self, lines: list[str]) -> None:
        for line in lines:
            self.send(line)

    def query_status(self, timeout: float | None = None) -> MachineStatus:
        """Send the realtime `?` and parse the status report.

        Lines that are not a status report (a late `ok`, ``[MSG:...]``) are
        skipped until the report arrives or the timeout runs out.
        """
        self._ser.write(b"?")
        deadline = time.monotonic() + (self._command_timeout if timeout is None else timeout)
        last = ""
        while True:
            raw = self._readline()
            if raw.startswith("<"):
                return self._parse_status(raw)
            if raw:
                last = raw
                logger.debug("skipping non-status line while waiting for '?': %r", raw)
            if time.monotonic() >= deadline:
                raise GrblError(f"no status report from GRBL (last line {last!r})")

    def _parse_status(self, raw: str) -> MachineStatus:
        state_match = _STATE_PATTERN.search(raw)
        pos_match = _POS_PATTERN.search(raw)
        if not state_match or not pos_match:
            raise GrblError(f"unparseable status: {raw!r}")

        wco_match = _WCO_PATTERN.search(raw)
        if wco_match:
            self._wco = (float(wco_match["x"]), float(wco_match["y"]), float(wco_match["z"]))
            self._wco_seen = True
        wx, wy, wz = self._wco

        px, py, pz = float(pos_match["x"]), float(pos_match["y"]), float(pos_match["z"])
        if pos_match["kind"] == "WPos":
            px, py, pz = px + wx, py + wy, pz + wz  # convert to machine coordinates

        return MachineStatus(
            state=state_match["state"],
            mpos_x=px,
            mpos_y=py,
            mpos_z=pz,
            wco_x=wx,
            wco_y=wy,
            wco_z=wz,
        )

    def refresh_work_offset(self) -> bool:
        """Poll status until GRBL reports its work coordinate offset (WCO).

        Returns True if a WCO was seen. If not, positions are reported assuming
        a zero offset, which is only right when work and machine coordinates match.
        """
        for _ in range(_WCO_REFRESH_QUERIES):
            self.query_status()
            if self._wco_seen:
                return True
        logger.warning("GRBL never reported a work coordinate offset; assuming WCO = 0")
        return False

    def wait_until_idle(
        self, poll_interval: float = 0.2, timeout: float = MOTION_TIMEOUT
    ) -> MachineStatus:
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

    def wait_for_motion_complete(self, timeout: float = MOTION_TIMEOUT) -> MachineStatus:
        """Block until every buffered move has finished, then return the status.

        GRBL answers `ok` to a move as soon as it is queued, and for a moment
        afterwards the state can still read Idle. A zero-length dwell (G4) is
        only acknowledged once the planner buffer is empty, which closes that gap.
        """
        self.send("G4 P0.01", timeout=timeout)
        return self.wait_until_idle(timeout=timeout)

    def home(self) -> None:
        logger.info("homing (this will move the machine)...")
        # GRBL only replies `ok` to $H once the homing cycle has finished.
        self.send("$H", timeout=HOMING_TIMEOUT)
        self.wait_until_idle(timeout=HOMING_TIMEOUT)
        logger.info("home complete")

    def soft_reset(self) -> None:
        """Ctrl-X to GRBL — halts motion immediately."""
        logger.warning("soft-reset sent")
        self._ser.write(b"\x18")

    def close(self) -> None:
        self._ser.close()
