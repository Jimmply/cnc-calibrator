"""Fake serial that mimics GRBL well enough to exercise the calibrator without hardware.

The simulator understands the subset of GRBL used by this project:
- `G0`/`G1` X/Y/Z moves (updates position, replies `ok`)
- `G21`, `G90` (accepts, replies `ok`)
- `$H` (homes to 0,0,0, replies `ok`)
- `?` (returns a status report like `<Idle|MPos:x,y,z|...>`)
- Soft reset (`\x18`), wake (`\r\n\r\n`) — logged but no-op state change.
"""

from __future__ import annotations

import logging
import re
from dataclasses import dataclass

logger = logging.getLogger(__name__)

_MOVE_PATTERN = re.compile(r"G0*[01]\b")
_XYZ_PATTERN = re.compile(r"([XYZ])(-?\d+\.?\d*)")


@dataclass
class SimulatedMachineState:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    state: str = "Idle"


class SimulatedGrblSerial:
    """Duck-typed as pyserial.Serial. Just enough to satisfy GrblController."""

    def __init__(self, initial_state: SimulatedMachineState | None = None):
        self.state = initial_state or SimulatedMachineState()
        self._out_buffer: list[bytes] = []
        self._greeted = False

    def write(self, data: bytes) -> int:
        text = data.decode(errors="ignore")

        # Handle wake sequence
        if data == b"\r\n\r\n":
            if not self._greeted:
                self._out_buffer.append(b"Grbl 1.1h [SIM]\r\n")
                self._greeted = True
            return len(data)

        if data == b"\x18":  # soft reset
            self._out_buffer.append(b"Grbl 1.1h [SIM soft-reset]\r\n")
            return len(data)

        if data == b"?":
            self._out_buffer.append(
                f"<{self.state.state}|MPos:{self.state.x:.3f},{self.state.y:.3f},{self.state.z:.3f}|FS:0,0>\r\n".encode()
            )
            return len(data)

        # Parse and apply the G-code line
        for line in text.splitlines():
            line = line.strip()
            if not line:
                continue
            self._apply_line(line)
            self._out_buffer.append(b"ok\r\n")

        return len(data)

    def _apply_line(self, line: str) -> None:
        upper = line.upper()
        if upper == "$H":
            self.state.x = 0.0
            self.state.y = 0.0
            self.state.z = 0.0
            logger.info("[SIM] homed to 0,0,0")
            return
        if _MOVE_PATTERN.search(upper):
            for axis, val in _XYZ_PATTERN.findall(upper):
                v = float(val)
                if axis == "X":
                    self.state.x = v
                elif axis == "Y":
                    self.state.y = v
                elif axis == "Z":
                    self.state.z = v
            logger.info("[SIM] moved to (%.3f, %.3f, %.3f)", self.state.x, self.state.y, self.state.z)

    def readline(self) -> bytes:
        if not self._out_buffer:
            return b""
        return self._out_buffer.pop(0)

    def read_all(self) -> bytes:
        data = b"".join(self._out_buffer)
        self._out_buffer.clear()
        return data

    @property
    def in_waiting(self) -> int:
        return sum(len(chunk) for chunk in self._out_buffer)

    def close(self) -> None:
        logger.info("[SIM] closed")
