"""Fake serial that mimics GRBL well enough to exercise the calibrator without hardware.

The simulator understands the subset of GRBL used by this project:
- `G0`/`G1` X/Y/Z moves in work coordinates (updates position, replies `ok`)
- `G4`, `G21`, `G90` and other lines (accepts, replies `ok`)
- `$H` (homes to machine 0,0,0, replies `ok`) and `$X` (clears the alarm lock)
- `?` (returns a status report like `<Idle|MPos:x,y,z|FS:0,0|WCO:...>`)
- Soft reset (`\\x18`), wake (`\\r\\n\\r\\n`)

Like a real GRBL with homing enabled, it can start in the alarm lock
(``alarm_on_startup=True``), where every G-code line is rejected with
``error:9`` until `$H` or `$X`.
"""

from __future__ import annotations

import logging
import re
from dataclasses import dataclass

logger = logging.getLogger(__name__)

_MOVE_PATTERN = re.compile(r"\bG0*[01]\b")
_XYZ_PATTERN = re.compile(r"([XYZ])(-?\d+\.?\d*)")


@dataclass
class SimulatedMachineState:
    x: float = 0.0  # machine coordinates
    y: float = 0.0
    z: float = 0.0
    state: str = "Idle"


class SimulatedGrblSerial:
    """Duck-typed as pyserial.Serial. Just enough to satisfy GrblController."""

    def __init__(
        self,
        initial_state: SimulatedMachineState | None = None,
        alarm_on_startup: bool = False,
        work_offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ):
        self.state = initial_state or SimulatedMachineState()
        self.work_offset = work_offset
        self.history: list[str] = []  # every G-code line received, in order
        self._out_buffer: list[bytes] = []
        self._greeted = False
        self._locked = alarm_on_startup
        if alarm_on_startup:
            self.state.state = "Alarm"

    def write(self, data: bytes) -> int:
        text = data.decode(errors="ignore")

        if data == b"\r\n\r\n":
            if not self._greeted:
                self._out_buffer.append(b"Grbl 1.1h ['$' for help]\r\n")
                if self._locked:
                    self._out_buffer.append(b"[MSG:'$H'|'$X' to unlock]\r\n")
                self._greeted = True
            return len(data)

        if data == b"\x18":  # soft reset
            self._out_buffer.append(b"Grbl 1.1h ['$' for help]\r\n")
            return len(data)

        if data == b"?":
            ox, oy, oz = self.work_offset
            self._out_buffer.append(
                f"<{self.state.state}|MPos:{self.state.x:.3f},{self.state.y:.3f},{self.state.z:.3f}"
                f"|FS:0,0|WCO:{ox:.3f},{oy:.3f},{oz:.3f}>\r\n".encode()
            )
            return len(data)

        for line in text.splitlines():
            line = line.strip()
            if not line:
                continue
            self.history.append(line)
            self._out_buffer.append(self._apply_line(line))

        return len(data)

    def _apply_line(self, line: str) -> bytes:
        upper = line.upper()
        if upper == "$H":
            self.state.x = self.state.y = self.state.z = 0.0
            self._locked = False
            self.state.state = "Idle"
            logger.info("[SIM] homed to 0,0,0")
            return b"ok\r\n"
        if upper == "$X":
            self._locked = False
            self.state.state = "Idle"
            return b"[MSG:Caution: Unlocked]\r\nok\r\n"
        if self._locked:
            return b"error:9\r\n"  # G-code locked out during alarm
        if _MOVE_PATTERN.search(upper):
            ox, oy, oz = self.work_offset
            for axis, val in _XYZ_PATTERN.findall(upper):
                v = float(val)
                if axis == "X":
                    self.state.x = v + ox
                elif axis == "Y":
                    self.state.y = v + oy
                elif axis == "Z":
                    self.state.z = v + oz
            logger.info(
                "[SIM] moved to MPos (%.3f, %.3f, %.3f)", self.state.x, self.state.y, self.state.z
            )
        return b"ok\r\n"

    def readline(self) -> bytes:
        if not self._out_buffer:
            return b""
        chunk = self._out_buffer[0]
        line, sep, rest = chunk.partition(b"\n")
        if rest:
            self._out_buffer[0] = rest
        else:
            self._out_buffer.pop(0)
        return line + sep

    def read_all(self) -> bytes:
        data = b"".join(self._out_buffer)
        self._out_buffer.clear()
        return data

    @property
    def in_waiting(self) -> int:
        return sum(len(chunk) for chunk in self._out_buffer)

    def close(self) -> None:
        logger.info("[SIM] closed")
