"""4-element CNC calibration CLI. Real hardware, --simulate, or --dry-run.

Exit codes: 0 done, 1 cancelled at the safety prompt, 2 bad config,
3 run failed (GRBL error, tolerance abort, ...), 130 interrupted with Ctrl+C.
A partial report is written whenever a run stops early.
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from calibrator import (  # noqa: E402
    Calibrator,
    ConfigError,
    Element,
    EncoderConfig,
    MachineConfig,
    OutOfBoundsError,
    ToleranceViolation,
    validate_elements,
)
from dry_run import plan as plan_dry_run  # noqa: E402
from encoder import EncoderProtocolError, SerialEncoder, SimulatedEncoder  # noqa: E402
from grbl import GrblController, GrblError  # noqa: E402
from simulator import SimulatedGrblSerial  # noqa: E402

logger = logging.getLogger("calibrate")

EXIT_OK, EXIT_CANCELLED, EXIT_CONFIG, EXIT_RUN_FAILED, EXIT_INTERRUPTED = 0, 1, 2, 3, 130

_MISSING = object()


def _get(cfg: dict, dotted: str, default=_MISSING):
    """Look up 'a.b.c' in nested config dicts with a readable error if it's missing."""
    node = cfg
    for key in dotted.split("."):
        if not isinstance(node, dict) or key not in node or node[key] is None:
            if default is not _MISSING:
                return default
            raise ConfigError(f"missing config value: {dotted}")
        node = node[key]
    return node


def _num(cfg: dict, dotted: str, default=_MISSING) -> float:
    value = _get(cfg, dotted, default)
    try:
        return float(value)
    except (TypeError, ValueError):
        raise ConfigError(f"{dotted} must be a number, got {value!r}") from None


def load_config(path: Path) -> dict:
    try:
        with open(path) as f:
            cfg = yaml.safe_load(f)
    except FileNotFoundError:
        raise ConfigError(f"config file not found: {path}") from None
    except yaml.YAMLError as exc:
        raise ConfigError(f"config file is not valid YAML: {exc}") from None
    if not isinstance(cfg, dict):
        raise ConfigError(f"config file {path} is empty or not a mapping")
    return cfg


def build_machine_config(cfg: dict) -> MachineConfig:
    init = _get(cfg, "startup.init_gcode", ["G21", "G90"])
    if not isinstance(init, list):
        raise ConfigError("startup.init_gcode must be a list of G-code lines")
    return MachineConfig(
        work_area_x=_num(cfg, "machine.work_area.x_mm"),
        work_area_y=_num(cfg, "machine.work_area.y_mm"),
        feed_rate=_num(cfg, "machine.feed_rate_mm_per_min"),
        travel_feed_rate=_num(cfg, "machine.travel_feed_rate_mm_per_min"),
        safe_z=_num(cfg, "machine.safe_z_mm"),
        init_gcode=[str(g) for g in init],
        home_first=bool(_get(cfg, "startup.home_first", True)),
        return_to_origin=bool(_get(cfg, "finish.return_to_origin", True)),
    )


def build_encoder_config(cfg: dict) -> EncoderConfig:
    if not _get(cfg, "encoder.enabled", False):
        return EncoderConfig(enabled=False)
    return EncoderConfig(
        enabled=True,
        tolerance_mm=_num(cfg, "encoder.tolerance_mm"),
        action_on_out_of_tolerance=str(_get(cfg, "encoder.action_on_out_of_tolerance", "warn")),
        max_retries=int(_num(cfg, "encoder.max_retries", 0)),
        retry_backoff_mm=_num(cfg, "encoder.retry_backoff_mm", 1.0),
        repeatability_mm=(
            None
            if _get(cfg, "encoder.repeatability_mm", None) is None
            else _num(cfg, "encoder.repeatability_mm")
        ),
    )


def build_encoder(cfg: dict, simulate_hardware: bool):
    """Return (encoder, EncoderConfig). Opens the serial encoder only on real hardware."""
    ec = build_encoder_config(cfg)
    if not ec.enabled:
        return None, ec
    enc_type = _get(cfg, "encoder.type", "simulated")
    if enc_type not in ("simulated", "serial"):
        raise ConfigError(f"encoder.type must be 'simulated' or 'serial', got {enc_type!r}")
    if enc_type == "simulated" or simulate_hardware:
        if not simulate_hardware:
            logger.warning(
                "encoder.type is 'simulated' on REAL hardware: encoder readings are GRBL's own "
                "position plus noise, so they verify nothing. Set encoder.type: serial or "
                "encoder.enabled: false."
            )
        noise = _num(cfg, "encoder.simulated.noise_std_mm", 0.02)
        logger.info("using SimulatedEncoder (noise_std=%.4f mm)", noise)
        return SimulatedEncoder(
            noise_std_mm=noise,
            drift_x_mm=_num(cfg, "encoder.simulated.drift_x_mm", 0.0),
            drift_y_mm=_num(cfg, "encoder.simulated.drift_y_mm", 0.0),
            seed=_get(cfg, "encoder.simulated.seed", 42),
            scale_x_pct=_num(cfg, "encoder.simulated.scale_x_pct", 0.0),
            scale_y_pct=_num(cfg, "encoder.simulated.scale_y_pct", 0.0),
            squareness_error_deg=_num(cfg, "encoder.simulated.squareness_error_deg", 0.0),
        ), ec
    port = str(_get(cfg, "encoder.serial.port"))
    baud = int(_num(cfg, "encoder.serial.baudrate", 9600))
    logger.info("using SerialEncoder at %s @ %d", port, baud)
    return SerialEncoder(
        port=port, baudrate=baud, timeout=_num(cfg, "encoder.serial.timeout_seconds", 2.0)
    ), ec


def build_elements(cfg: dict) -> list[Element]:
    raw = _get(cfg, "elements")
    if not isinstance(raw, list) or not raw:
        raise ConfigError("elements must be a non-empty list")
    elements = []
    for i, e in enumerate(raw):
        if not isinstance(e, dict):
            raise ConfigError(f"elements[{i}] must be a mapping")
        fix = e.get("fix_action") or {}  # tolerate `fix_action:` left empty / null
        elements.append(
            Element(
                name=str(_get(e, "name")),
                target_x_mm=_num(e, "target_x_mm"),
                target_y_mm=_num(e, "target_y_mm"),
                wait_for_operator=bool(fix.get("wait_for_operator", True)),
                fix_command=fix.get("command"),
            )
        )
    return elements


def open_serial(cfg: dict, port_override: str | None, simulate: bool):
    if simulate:
        logger.info("SIMULATOR MODE — no real machine will be moved.")
        return SimulatedGrblSerial()
    import serial  # imported here so simulate mode doesn't require pyserial

    port = port_override or str(_get(cfg, "serial.port"))
    baud = int(_num(cfg, "serial.baudrate", 115200))
    logger.info("opening serial port %s @ %d baud", port, baud)
    return serial.Serial(port, baud, timeout=_num(cfg, "serial.timeout_seconds", 5))


def print_summary(calibrator: Calibrator, completed: bool) -> None:
    title = (
        "DONE — all elements calibrated"
        if completed
        else (f"STOPPED — {len(calibrator.results)}/{len(calibrator.elements)} elements calibrated")
    )
    print("\n" + "=" * 60)
    print(f"  {title}")
    print("=" * 60)
    for r in calibrator.results:
        d = r.to_dict()
        grbl = d["grbl_reported"]
        enc = d["encoder_measured"]
        enc_str = (
            f"enc=({enc['x_mm']:>6.2f},{enc['y_mm']:>6.2f})"
            f" {'OK ' if d['within_tolerance'] else 'OOT'}"
            if enc
            else "enc=disabled"
        )
        retry = f"  ({r.attempts} tries)" if r.attempts > 1 else ""
        print(
            f"  {d['element']:<15}  target=({d['target']['x_mm']:>6.2f},{d['target']['y_mm']:>6.2f})  "
            f"grbl=({grbl['x_mm']:>6.2f},{grbl['y_mm']:>6.2f})  {enc_str}{retry}"
        )

    stats = calibrator.summary_stats()
    if stats:
        tvg = stats["target_vs_grbl"]
        print(
            f"\n  target-vs-grbl deltas: "
            f"X mean|abs|={tvg['x']['mean_abs']:.3f} max={tvg['x']['max_abs']:.3f}  "
            f"Y mean|abs|={tvg['y']['mean_abs']:.3f} max={tvg['y']['max_abs']:.3f}  (mm)"
        )
        if "grbl_vs_encoder" in stats:
            gve = stats["grbl_vs_encoder"]
            print(
                f"  grbl-vs-encoder deltas: "
                f"X mean={gve['x']['mean']:+.3f} max|abs|={gve['x']['max_abs']:.3f}  "
                f"Y mean={gve['y']['mean']:+.3f} max|abs|={gve['y']['max_abs']:.3f}  "
                f"max radial={gve['max_radial']:.3f}  (mm)"
            )
            print(
                f"  out of tolerance: {gve['n_out_of_tolerance']}/{stats['n_elements']}  "
                f"retried: {gve['n_retried']}"
            )
        em = stats.get("error_model")
        if em:
            print(
                f"\n  error model (fit on {em['n_points']} points, residual rms {em['residual_rms_mm']:.3f} mm):"
            )
            for line in format_error_model(em):
                print("    " + line)
    print("=" * 60 + "\n")


def _ci(value: float | None, unit: str, digits: int) -> str:
    return "" if value is None else f" ± {value:.{digits}f}{unit}"


def format_error_model(em: dict) -> list[str]:
    """Human-readable lines for the fitted error model, with what to do about each term."""
    ci, sig = em["ci95"], em["significant"]
    lines = []
    for axis, setting in (("x", "$100"), ("y", "$101")):
        pct = em[f"scale_{axis}_error_pct"]
        head = f"{axis.upper()} scale {pct:+.3f}%{_ci(ci[f'scale_{axis}_pct'], '%', 3)}"
        if sig[f"scale_{axis}"] is False:
            lines.append(f"{head}  -> within noise, leave {setting} as is")
        else:
            lines.append(
                f"{head}  -> multiply {setting} by {em[f'steps_per_mm_factor_{axis}']:.5f}"
            )
    sq = (
        f"squareness {em['squareness_error_deg']:+.4f}{_ci(ci['squareness_deg'], '', 4)} deg "
        f"({em['squareness_mm_per_100mm']:+.3f} mm per 100 mm)"
    )
    lines.append(
        sq
        + (
            "  -> within noise"
            if sig["squareness"] is False
            else "  -> mechanical, check the gantry"
        )
    )
    off = em["offset_at_work_zero_mm"]
    lines.append(f"offset at work zero X {off['x']:+.3f} Y {off['y']:+.3f} mm")
    if em["noise_source"] is None:
        lines.append("no intervals: add a calibration point or set encoder.repeatability_mm")
    elif em["noise_source"] == "residuals" and em["degrees_of_freedom"] < 4:
        lines.append(
            f"intervals estimated from only {em['degrees_of_freedom']} degrees of freedom: "
            "set encoder.repeatability_mm or add points for steadier ones"
        )
    return lines


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="CNC 4-element calibrator (GRBL)")
    parser.add_argument("--config", default=str(REPO_ROOT / "config" / "calibration.yaml"))
    parser.add_argument("--port", help="Override serial port from config")
    parser.add_argument(
        "--output",
        help="Where to write the JSON report (a .csv is written next to it). "
        "Defaults to output.positions_file in the config.",
    )
    parser.add_argument("--simulate", action="store_true", help="Run against built-in simulator")
    parser.add_argument(
        "--no-confirm", action="store_true", help="Skip the safety confirmation prompt"
    )
    parser.add_argument(
        "--auto",
        action="store_true",
        help="Skip per-element operator prompts (auto-advance). Useful for simulator "
        "dry runs and unattended calibration cycles.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print every G-code command that would be sent, without opening the "
        "serial port. No motion, no hardware.",
    )
    parser.add_argument("-v", "--verbose", action="store_true", help="Debug logging")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s | %(levelname)s | %(message)s",
    )

    try:
        cfg = load_config(Path(args.config))
        machine = build_machine_config(cfg)
        elements = build_elements(cfg)
        encoder_config = build_encoder_config(cfg)
        out_path = (
            Path(args.output)
            if args.output
            else REPO_ROOT / str(_get(cfg, "output.positions_file", "output/positions.json"))
        )
        # Check targets before printing a plan or touching a port.
        validate_elements(machine, elements)
    except (ConfigError, OutOfBoundsError) as exc:
        logger.error("config error: %s", exc)
        return EXIT_CONFIG

    log_file = _get(cfg, "output.log_file", None)
    if log_file and not args.dry_run:
        log_path = REPO_ROOT / str(log_file)
        log_path.parent.mkdir(parents=True, exist_ok=True)
        handler = logging.FileHandler(log_path)
        handler.setFormatter(
            logging.Formatter("%(asctime)s | %(levelname)s | %(name)s | %(message)s")
        )
        logging.getLogger().addHandler(handler)

    if args.auto:
        for e in elements:
            e.wait_for_operator = False

    print("\n" + "=" * 60)
    print(
        f"  {len(elements)}-element CNC calibration — "
        f"{machine.work_area_x:g}×{machine.work_area_y:g} mm"
    )
    print("=" * 60)
    for i, e in enumerate(elements, start=1):
        print(f"  {i}. {e.name:<15}  ->  X={e.target_x_mm:>6.2f}  Y={e.target_y_mm:>6.2f}")
    print(
        f"  home_first={machine.home_first}  safe_Z={machine.safe_z}  "
        f"feed={machine.feed_rate:g}mm/min  simulate={args.simulate}"
    )
    print("=" * 60 + "\n")

    if args.dry_run:
        print("\n# --- DRY RUN: no serial port opened, no motion commanded ---")
        for line in plan_dry_run(machine, elements, encoder_config):
            print(line)
        print("\n# --- end of dry-run plan ---\n")
        return EXIT_OK

    if not args.no_confirm and not args.simulate:
        try:
            answer = input("Machine will MOVE. Type 'yes' to proceed: ").strip().lower()
        except EOFError:
            answer = ""
        if answer != "yes":
            print("aborted.")
            return EXIT_CANCELLED

    try:
        encoder, encoder_config = build_encoder(cfg, simulate_hardware=args.simulate)
    except ConfigError as exc:
        logger.error("config error: %s", exc)
        return EXIT_CONFIG

    ser = open_serial(cfg, args.port, args.simulate)
    wake_delay = 0.0 if args.simulate else _num(cfg, "startup.wake_delay_seconds", 2.0)
    controller = GrblController(ser, wake_delay_seconds=wake_delay)
    calibrator = Calibrator(
        controller, machine, elements, encoder=encoder, encoder_config=encoder_config
    )

    exit_code, error = EXIT_OK, None
    try:
        calibrator.run()
    except KeyboardInterrupt:
        # Ctrl+C: halt motion first, then write whatever was measured.
        logger.warning("interrupt caught — sending GRBL soft-reset")
        controller.soft_reset()
        exit_code, error = EXIT_INTERRUPTED, "interrupted by operator"
    except (GrblError, ToleranceViolation, EncoderProtocolError, RuntimeError) as exc:
        logger.error("calibration stopped: %s", exc)
        exit_code, error = EXIT_RUN_FAILED, str(exc)
    finally:
        controller.close()
        if encoder is not None:
            encoder.close()

    completed = exit_code == EXIT_OK
    calibrator.save_results(out_path, completed=completed, error=error)
    print_summary(calibrator, completed)
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
