"""4-element CNC calibration CLI. Real hardware or --simulate."""

from __future__ import annotations

import argparse
import logging
import signal
import sys
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from calibrator import Calibrator, Element, MachineConfig  # noqa: E402
from grbl import GrblController  # noqa: E402
from simulator import SimulatedGrblSerial  # noqa: E402

logging.basicConfig(level=logging.INFO, format="%(asctime)s | %(levelname)s | %(message)s")
logger = logging.getLogger("calibrate")


def load_config(path: Path) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def build_machine_config(cfg: dict) -> MachineConfig:
    m = cfg["machine"]
    return MachineConfig(
        work_area_x=float(m["work_area"]["x_mm"]),
        work_area_y=float(m["work_area"]["y_mm"]),
        feed_rate=float(m["feed_rate_mm_per_min"]),
        travel_feed_rate=float(m["travel_feed_rate_mm_per_min"]),
        safe_z=float(m["safe_z_mm"]),
        init_gcode=list(cfg["startup"]["init_gcode"]),
        home_first=bool(cfg["startup"]["home_first"]),
        return_to_origin=bool(cfg["finish"]["return_to_origin"]),
    )


def build_elements(cfg: dict) -> list[Element]:
    return [
        Element(
            name=e["name"],
            target_x_mm=float(e["target_x_mm"]),
            target_y_mm=float(e["target_y_mm"]),
            wait_for_operator=bool(e.get("fix_action", {}).get("wait_for_operator", True)),
            fix_command=e.get("fix_action", {}).get("command"),
        )
        for e in cfg["elements"]
    ]


def open_serial(cfg: dict, port_override: str | None, simulate: bool):
    if simulate:
        logger.info("SIMULATOR MODE — no real machine will be moved.")
        return SimulatedGrblSerial()
    import serial  # imported here so simulate mode doesn't require pyserial
    s_cfg = cfg["serial"]
    port = port_override or s_cfg["port"]
    logger.info("opening serial port %s @ %d baud", port, s_cfg["baudrate"])
    return serial.Serial(port, s_cfg["baudrate"], timeout=s_cfg["timeout_seconds"])


def main() -> int:
    parser = argparse.ArgumentParser(description="CNC 4-element calibrator (GRBL)")
    parser.add_argument("--config", default=str(REPO_ROOT / "config" / "calibration.yaml"))
    parser.add_argument("--port", help="Override serial port from config")
    parser.add_argument("--simulate", action="store_true", help="Run against built-in simulator")
    parser.add_argument("--no-confirm", action="store_true", help="Skip the safety confirmation prompt")
    parser.add_argument("--auto", action="store_true",
                        help="Skip per-element operator prompts (auto-advance). Useful for simulator dry runs and unattended calibration cycles.")
    args = parser.parse_args()

    cfg = load_config(Path(args.config))
    machine = build_machine_config(cfg)
    elements = build_elements(cfg)
    if args.auto:
        for e in elements:
            e.wait_for_operator = False

    print("\n" + "=" * 60)
    print(f"  4-element CNC calibration — {machine.work_area_x:.0f}×{machine.work_area_y:.0f} mm")
    print("=" * 60)
    for i, e in enumerate(elements, start=1):
        print(f"  {i}. {e.name:<15}  ->  X={e.target_x_mm:>6.2f}  Y={e.target_y_mm:>6.2f}")
    print(f"  home_first={machine.home_first}  safe_Z={machine.safe_z}  "
          f"feed={machine.feed_rate:.0f}mm/min  simulate={args.simulate}")
    print("=" * 60 + "\n")

    if not args.no_confirm and not args.simulate:
        answer = input("Machine will MOVE. Type 'yes' to proceed: ").strip().lower()
        if answer != "yes":
            print("aborted.")
            return 1

    ser = open_serial(cfg, args.port, args.simulate)
    controller = GrblController(ser, wake_delay_seconds=cfg["startup"]["wake_delay_seconds"])

    # Wire Ctrl+C to GRBL soft-reset instead of Python exception
    def emergency_stop(_sig, _frame):
        logger.warning("interrupt caught — sending GRBL soft-reset")
        try:
            controller.soft_reset()
        finally:
            sys.exit(130)
    signal.signal(signal.SIGINT, emergency_stop)

    calibrator = Calibrator(controller, machine, elements)
    try:
        results = calibrator.run()
    finally:
        controller.close()

    out_path = REPO_ROOT / cfg["output"]["positions_file"]
    calibrator.save_results(out_path)

    print("\n" + "=" * 60)
    print("  DONE — all 4 elements calibrated")
    print("=" * 60)
    for r in results:
        d = r.to_dict()
        print(f"  {d['element']:<15}  target=({d['target']['x_mm']:>6.2f},{d['target']['y_mm']:>6.2f})  "
              f"actual=({d['actual']['x_mm']:>6.2f},{d['actual']['y_mm']:>6.2f})  "
              f"delta=({d['delta_mm']['x']:+.3f},{d['delta_mm']['y']:+.3f})")
    print("=" * 60 + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
