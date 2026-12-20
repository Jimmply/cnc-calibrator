"""End-to-end tests of scripts/calibrate.py in simulator and dry-run modes."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location(
    "calibrate_cli", REPO_ROOT / "scripts" / "calibrate.py"
)
cli = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cli)


def _base_config() -> dict:
    with open(REPO_ROOT / "config" / "calibration.yaml") as f:
        cfg = yaml.safe_load(f)
    cfg["output"]["log_file"] = None  # keep tests from writing into the repo's logs/
    return cfg


def _write(tmp_path: Path, cfg: dict) -> Path:
    path = tmp_path / "cfg.yaml"
    path.write_text(yaml.safe_dump(cfg))
    return path


def _run(tmp_path: Path, cfg: dict, *extra: str) -> tuple[int, Path]:
    out = tmp_path / "out" / "positions.json"
    code = cli.main(
        [
            "--config",
            str(_write(tmp_path, cfg)),
            "--output",
            str(out),
            "--simulate",
            "--no-confirm",
            "--auto",
            *extra,
        ]
    )
    return code, out


def test_shipped_config_runs_cleanly_in_simulator(tmp_path):
    code, out = _run(tmp_path, _base_config())
    assert code == cli.EXIT_OK
    report = json.loads(out.read_text())
    assert report["completed"] is True
    assert report["n_calibrated"] == 4
    assert out.with_suffix(".csv").exists()


def test_tolerance_abort_writes_partial_report_and_exit_code(tmp_path):
    cfg = _base_config()
    cfg["encoder"]["action_on_out_of_tolerance"] = "abort"
    cfg["encoder"]["simulated"]["drift_x_mm"] = 1.0
    code, out = _run(tmp_path, cfg)
    assert code == cli.EXIT_RUN_FAILED
    report = json.loads(out.read_text())
    assert report["completed"] is False
    assert "encoder disagrees" in report["error"]


def test_typo_in_tolerance_action_is_a_config_error(tmp_path):
    cfg = _base_config()
    cfg["encoder"]["action_on_out_of_tolerance"] = "abrot"
    code, out = _run(tmp_path, cfg)
    assert code == cli.EXIT_CONFIG
    assert not out.exists()


def test_missing_key_is_a_config_error_not_a_traceback(tmp_path, caplog):
    cfg = _base_config()
    del cfg["machine"]["feed_rate_mm_per_min"]
    code, _ = _run(tmp_path, cfg)
    assert code == cli.EXIT_CONFIG
    assert "machine.feed_rate_mm_per_min" in caplog.text


def test_out_of_bounds_target_is_rejected_before_any_run(tmp_path):
    cfg = _base_config()
    cfg["elements"][0]["target_x_mm"] = 75.0
    code, out = _run(tmp_path, cfg)
    assert code == cli.EXIT_CONFIG
    assert not out.exists()


def test_null_fix_action_is_tolerated(tmp_path):
    cfg = _base_config()
    cfg["elements"][0]["fix_action"] = None
    code, _ = _run(tmp_path, cfg)
    assert code == cli.EXIT_OK


def test_missing_config_file_is_a_config_error(tmp_path):
    assert cli.main(["--config", str(tmp_path / "nope.yaml"), "--simulate"]) == cli.EXIT_CONFIG


def test_dry_run_prints_homing_before_init_and_opens_no_port(tmp_path, capsys, monkeypatch):
    def _no_serial(*_a, **_k):
        raise AssertionError("dry-run must not open a serial port")

    monkeypatch.setattr(cli, "open_serial", _no_serial)
    code = cli.main(["--config", str(_write(tmp_path, _base_config())), "--dry-run"])
    assert code == cli.EXIT_OK
    out = capsys.readouterr().out
    assert out.index("$H") < out.index("G21")
    assert "back off to" in out


def test_real_hardware_refuses_without_yes(tmp_path, monkeypatch):
    monkeypatch.setattr("builtins.input", lambda _msg: "no")
    code = cli.main(["--config", str(_write(tmp_path, _base_config())), "--auto"])
    assert code == cli.EXIT_CANCELLED


def test_simulated_encoder_on_real_hardware_warns(caplog):
    cfg = _base_config()
    enc, _ = cli.build_encoder(cfg, simulate_hardware=False)
    assert enc is not None
    assert "verify nothing" in caplog.text
