# CNC 4-Element Calibrator

Step-by-step calibration wizard for a GRBL-based CNC. Moves the machine to 4 target (X, Y) points on a **59 × 59 mm** work area, pausing at each one so the operator can lock the fixture in place, then advances to the next.

Includes a **built-in simulator** so you can rehearse the sequence without touching the real machine, and an **external encoder feedback loop** that independently measures the true position after each move and flags any disagreement with GRBL.

## What it does

On startup it wakes GRBL, homes (`$H`) and only then sends the init G-code: a GRBL with homing enabled boots in an alarm lock and rejects every G-code line until it has homed.

Then, for each of 4 configured elements (default: corners of a 39×39 mm inner square with 10 mm margin):

1. Raise Z to safe height
2. Move X/Y to the target coordinates
3. Wait until the move has actually finished (a `G4` dwell, then poll until `Idle`)
4. Read the external encoder and compare it with GRBL's reported position (tolerance check); if it's out of tolerance, back off and re-approach up to `max_retries` times
5. Optionally fire a custom G/M command (e.g. `M62 P0` for a solenoid)
6. Wait for the operator to confirm the fixture is locked
7. Log target, GRBL-reported, encoder-measured, within-tolerance and number of attempts
8. Advance to the next element

After all four it optionally raises Z and returns to origin, then writes a JSON report and a CSV. If the run stops early (tolerance abort, GRBL error, Ctrl+C), the report is still written with `"completed": false` and the reason.

## Closed-loop encoder verification

GRBL is an open-loop stepper controller — it *commands* a position but has no way to confirm the axis actually got there (missed steps, backlash, mechanical slop). This project adds an independent position source: an external encoder that reports the real (X, Y) after each move. The calibrator compares the two and applies a configurable tolerance policy.

```yaml
encoder:
  enabled: true
  type: "simulated"                 # "simulated" | "serial"
  tolerance_mm: 0.05                # max allowed |GRBL - encoder| on each axis
  action_on_out_of_tolerance: "warn"  # "warn" | "abort" | "prompt"
  max_retries: 1                    # back off and re-approach before applying the action
  retry_backoff_mm: 1.0
```

A retry doesn't just resend the same move: GRBL believes it's already at the target, so an identical `G1` would not move the axis at all. Instead the calibrator retreats by `retry_backoff_mm` and approaches the target again from the same side, which also takes backlash out of the reading.

Positions are compared in **work coordinates** (the frame the `G1 X.. Y..` targets are written in). GRBL's status report gives machine coordinates plus a work offset (`WCO`), and the controller converts between them, so a non-zero `G54` offset doesn't show up as a fake calibration error. Both `$10` report modes (MPos or WPos) are handled.

Backends:
- `SimulatedEncoder` — returns commanded position + gaussian noise (for tests, demos, and dry-runs). On real hardware it verifies nothing, so the CLI warns loudly if the config still says `type: "simulated"`.
- `SerialEncoder` — reads a serial device that prints `X,Y\n` in mm. Subclass and override `_query()` to adapt to a specific encoder (Renishaw, Heidenhain, Arduino QEI, etc.).

Sample summary from `--simulate`:

```
front-left       target=( 10.00, 10.00)  grbl=( 10.00, 10.00)  enc=( 10.00, 10.00) OK
front-right      target=( 49.00, 10.00)  grbl=( 49.00, 10.00)  enc=( 49.00, 10.01) OK
back-right       target=( 49.00, 49.00)  grbl=( 49.00, 49.00)  enc=( 49.00, 48.97) OK
back-left        target=( 10.00, 49.00)  grbl=( 10.00, 49.00)  enc=( 10.01, 48.99) OK

grbl-vs-encoder deltas: X mean=-0.000 max|abs|=0.007  Y mean=-0.006 max|abs|=0.030  max radial=0.030  (mm)
out of tolerance: 0/4  retried: 0
```

The signed mean is the useful number for calibration: a consistent offset on one axis points at a systematic error (steps/mm, a shifted fixture), while a large spread with a near-zero mean points at backlash or noise.

## Safety features

- Every target is validated against the 59×59 mm work envelope before ANY motion, along with feed rates, tolerance and the out-of-tolerance action (a typo like `"abrot"` is rejected up front instead of quietly behaving like `"warn"`).
- Safe Z raise before every X/Y move, including the return to origin.
- Every G-code line must be acknowledged with `ok`; `error:N`, `ALARM:N` or no reply at all stops the run instead of carrying on.
- Feed hold and safety-door states (`Hold:0`, `Door:1`) are understood while waiting for a move.
- `Ctrl+C` sends a GRBL soft-reset (`\x18`) so motion halts immediately, then saves what was measured.
- Requires explicit `yes` confirmation before real-hardware runs; skip with `--no-confirm` at your own risk.
- Homing (`$H`) is on by default; if your machine lacks endstops set `home_first: false` in the config.

## Quick start

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Rehearse against the simulator (no hardware needed):
python scripts/calibrate.py --simulate

# Print every G-code line a run would send, without opening a port:
python scripts/calibrate.py --dry-run

# Real hardware:
python scripts/calibrate.py --port /dev/tty.usbserial-XXXX
```

Other flags: `--auto` skips the per-element operator prompts, `--output PATH` changes where the report goes, `--config PATH` picks another config, `-v` turns on debug logging.

Exit codes: `0` done, `1` cancelled at the safety prompt, `2` bad config, `3` run stopped (GRBL error or tolerance abort), `130` Ctrl+C.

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
pip install pytest
pytest
```

66 tests, no serial hardware required. They cover the GRBL protocol (informational lines, `error`/`ALARM` replies, timeouts, sub-states, `WCO`/`WPos` handling), the sequence on a simulator that boots in the alarm lock and has a work offset, the back-off retry, config validation, the report format, and the CLI end to end in simulator and dry-run modes.

## Project layout

```
cnc-calibrator/
├── config/calibration.yaml    # 4 elements + machine, encoder and output settings
├── scripts/calibrate.py       # CLI entry point (config loading, exit codes, summary)
├── src/
│   ├── grbl.py                # serial GRBL protocol
│   ├── calibrator.py          # 4-element sequence, retries, report + stats
│   ├── encoder.py             # external encoder backends + tolerance check
│   ├── dry_run.py             # prints the G-code plan without hardware
│   └── simulator.py           # in-process fake GRBL for testing
├── tests/                     # pytest suite (simulator + scripted serial)
├── logs/calibration.log       # runtime log (gitignored)
├── output/positions.json      # calibration report, plus positions.csv (gitignored)
├── requirements.txt
└── pyproject.toml
```

## Author

**Dmitry Shurkhai** — Manufacturing Data Scientist / Laseronics LLC
