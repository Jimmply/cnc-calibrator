# CNC 4-Element Calibrator

Step-by-step calibration wizard for a GRBL-based CNC. Moves the machine to 4 target (X, Y) points on a **59 × 59 mm** work area, pausing at each one so the operator can lock the fixture in place, then advances to the next.

Includes a **built-in simulator** so you can rehearse the sequence without touching the real machine, and an **external encoder feedback loop** that independently measures the true position after each move and flags any disagreement with GRBL.

## What it does

For each of 4 configured elements (default: corners of a 39×39 mm inner square with 10 mm margin):

1. Raise Z to safe height
2. Move X/Y to the target coordinates
3. Poll GRBL until state is `Idle`
4. Read the external encoder — compare against GRBL's commanded position (tolerance check)
5. Optionally fire a custom G/M command (e.g. `M62 P0` for a solenoid)
6. Wait for the operator to confirm the fixture is locked
7. Log target + GRBL-reported + encoder-measured + within-tolerance
8. Advance to the next element

After all four, optionally returns to origin and writes a JSON report.

## Closed-loop encoder verification

GRBL is an open-loop stepper controller — it *commands* a position but has no way to confirm the axis actually got there (missed steps, backlash, mechanical slop). This project adds an independent position source: an external encoder that reports the real (X, Y) after each move. The calibrator compares the two and applies a configurable tolerance policy.

```yaml
encoder:
  enabled: true
  type: "simulated"                 # "simulated" | "serial"
  tolerance_mm: 0.05                # max allowed |GRBL - encoder| on each axis
  action_on_out_of_tolerance: "warn"  # "warn" | "abort" | "prompt"
```

Backends:
- `SimulatedEncoder` — returns commanded position + gaussian noise (for tests, demos, and dry-runs).
- `SerialEncoder` — reads a serial device that prints `X,Y\n` in mm. Subclass and override `_query()` to adapt to a specific encoder (Renishaw, Heidenhain, Arduino QEI, etc.).

Sample output from `--simulate`:

```
front-left       target=( 10.00, 10.00)  grbl=( 10.00, 10.00)  enc=( 10.00, 10.00) OK
front-right      target=( 49.00, 10.00)  grbl=( 49.00, 10.00)  enc=( 49.00, 10.01) OK
back-right       target=( 49.00, 49.00)  grbl=( 49.00, 49.00)  enc=( 49.00, 48.97) OK
back-left        target=( 10.00, 49.00)  grbl=( 10.00, 49.00)  enc=( 10.01, 48.99) OK
```

## Safety features

- Every target is validated against the 59×59 mm work envelope before ANY motion.
- Safe Z raise before every X/Y move.
- `Ctrl+C` sends a GRBL soft-reset (`\x18`) — motion halts immediately.
- Requires explicit `yes` confirmation before real-hardware runs; skip with `--no-confirm` at your own risk.
- Homing (`$H`) is on by default; if your machine lacks endstops set `home_first: false` in the config.

## Quick start

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Rehearse against the simulator (no hardware needed):
python scripts/calibrate.py --simulate

# Real hardware:
python scripts/calibrate.py --port /dev/tty.usbserial-XXXX
```

## Configuration

Everything lives in [`config/calibration.yaml`](config/calibration.yaml):

```yaml
machine:
  work_area:  { x_mm: 59.0, y_mm: 59.0 }
  feed_rate_mm_per_min: 500
  safe_z_mm: 5.0

elements:
  - { name: "front-left",  target_x_mm: 10.0, target_y_mm: 10.0 }
  - { name: "front-right", target_x_mm: 49.0, target_y_mm: 10.0 }
  - { name: "back-right",  target_x_mm: 49.0, target_y_mm: 49.0 }
  - { name: "back-left",   target_x_mm: 10.0, target_y_mm: 49.0 }
```

To make a fixture solenoid fire at each stop instead of waiting for the operator:

```yaml
elements:
  - name: "front-left"
    target_x_mm: 10.0
    target_y_mm: 10.0
    fix_action:
      wait_for_operator: false
      command: "M62 P0"          # fires output 0
```

## Tests

```bash
pytest tests/ -v
```

Uses the simulator — no serial hardware required.

## Project layout

```
cnc-calibrator/
├── config/calibration.yaml    # 4 elements + machine params
├── scripts/calibrate.py       # CLI entry point
├── src/
│   ├── grbl.py                # serial GRBL protocol
│   ├── simulator.py           # in-process fake GRBL for testing
│   └── calibrator.py          # 4-element sequence orchestrator
├── tests/test_calibrator.py   # simulator-driven smoke tests
├── logs/                      # runtime logs (gitignored)
├── output/positions.json      # calibration report (gitignored)
├── requirements.txt
└── pyproject.toml
```

## Author

**Dmitry Shurkhai** — Manufacturing Data Scientist / Laseronics LLC
