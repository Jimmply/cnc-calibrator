"""Protocol-level tests for GrblController against scripted serial replies."""

from __future__ import annotations

import pytest

from grbl import GrblController, GrblError


class ScriptedSerial:
    """Replays a fixed list of reply lines, regardless of what is written."""

    def __init__(self, replies: list[str]):
        self.replies = [r.encode() + b"\r\n" for r in replies]
        self.written: list[bytes] = []

    def write(self, data: bytes) -> int:
        self.written.append(data)
        return len(data)

    def readline(self) -> bytes:
        return self.replies.pop(0) if self.replies else b""

    def read_all(self) -> bytes:
        data = b"".join(self.replies)
        self.replies.clear()
        return data

    @property
    def in_waiting(self) -> int:
        return 0

    def close(self) -> None:
        pass


def _ctrl(replies: list[str]) -> GrblController:
    return GrblController(ScriptedSerial(replies), wake_delay_seconds=0.0, command_timeout=0.05)


def test_send_skips_informational_lines_until_ok():
    ctrl = _ctrl(["[MSG:Caution: Unlocked]", "[GC:G0 G54 G17 G21 G90]", "ok"])
    assert ctrl.send("G21") == "ok"


def test_send_raises_on_error_reply():
    with pytest.raises(GrblError, match="error:9"):
        _ctrl(["error:9"]).send("G21")


def test_send_raises_on_alarm_reply():
    with pytest.raises(GrblError, match="ALARM:1"):
        _ctrl(["ALARM:1"]).send("G1 X10")


def test_send_raises_when_grbl_never_answers():
    # Used to return "" and carry on as if the line had been accepted.
    with pytest.raises(GrblError, match="no reply"):
        _ctrl([]).send("G21")


def test_status_with_substate_is_parsed():
    # Feed hold / safety door carry a sub-state, which used to be "unparseable".
    status = _ctrl(["<Hold:0|MPos:1.000,2.000,3.000|FS:0,0>"]).query_status()
    assert status.state == "Hold"
    assert (status.mpos_x, status.mpos_y, status.mpos_z) == (1.0, 2.0, 3.0)
    assert not status.is_idle


def test_status_converts_mpos_to_work_coordinates_with_wco():
    status = _ctrl(
        ["<Idle|MPos:-40.000,-30.000,-2.000|FS:0,0|WCO:-50.000,-40.000,-7.000>"]
    ).query_status()
    assert status.work_x == pytest.approx(10.0)
    assert status.work_y == pytest.approx(10.0)
    assert status.work_z == pytest.approx(5.0)


def test_status_in_wpos_mode_uses_last_known_wco():
    ctrl = _ctrl(
        [
            "<Idle|WPos:0.000,0.000,0.000|FS:0,0|WCO:-50.000,-40.000,0.000>",
            "<Idle|WPos:10.000,10.000,5.000|FS:0,0>",  # no WCO on this report
        ]
    )
    ctrl.query_status()
    status = ctrl.query_status()
    assert status.work_x == pytest.approx(10.0)
    assert status.mpos_x == pytest.approx(-40.0)


def test_query_status_skips_stray_lines():
    status = _ctrl(
        ["ok", "[MSG:Reset to continue]", "<Idle|MPos:0.000,0.000,0.000|FS:0,0>"]
    ).query_status()
    assert status.is_idle


def test_unparseable_status_raises():
    with pytest.raises(GrblError, match="unparseable"):
        _ctrl(["<Idle|FS:0,0>"]).query_status()


def test_wait_until_idle_raises_on_alarm():
    with pytest.raises(GrblError, match="ALARM"):
        _ctrl(["<Alarm|MPos:0.000,0.000,0.000|FS:0,0>"]).wait_until_idle(poll_interval=0.0)


def test_wait_for_motion_complete_waits_for_dwell_ok_before_polling():
    ser = ScriptedSerial(["ok", "<Idle|MPos:5.000,6.000,0.000|FS:0,0>"])
    ctrl = GrblController(ser, wake_delay_seconds=0.0, command_timeout=0.05)
    status = ctrl.wait_for_motion_complete(timeout=1.0)
    assert ser.written[0].startswith(b"G4")
    assert ser.written[1] == b"?"
    assert status.mpos_x == 5.0


def test_refresh_work_offset_reports_missing_wco():
    ctrl = _ctrl(["<Idle|MPos:0.000,0.000,0.000|FS:0,0>"] * 40)
    assert ctrl.refresh_work_offset() is False
    ctrl2 = _ctrl(["<Idle|MPos:0.000,0.000,0.000|FS:0,0|WCO:1.000,2.000,0.000>"])
    assert ctrl2.refresh_work_offset() is True
