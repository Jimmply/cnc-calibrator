# CNC 4-Element Calibrator

[![CI](https://github.com/Jimmply/cnc-calibrator/actions/workflows/ci.yml/badge.svg)](https://github.com/Jimmply/cnc-calibrator/actions/workflows/ci.yml)
[![Python 3.10 | 3.11 | 3.12](https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12-blue)](#quick-start)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)
[![Code style: Ruff](https://img.shields.io/badge/code%20style-ruff-261230)](https://github.com/astral-sh/ruff)
[![Checked with mypy](https://img.shields.io/badge/types-mypy-2a6db2)](https://mypy-lang.org/)

**Calibration wizard for a GRBL CNC that checks every move with an external encoder and tells you which machine setting is wrong.**

Step-by-step calibration wizard for a GRBL-based CNC. Moves the machine to 4 target (X, Y) points on a **59 × 59 mm** work area, pausing at each one so the operator can lock the fixture in place, then advances to the next.

Includes a **built-in simulator** so you can rehearse the sequence without touching the real machine, and an **external encoder feedback loop** that independently measures the true position after each move and flags any disagreement with GRBL.

**Key result:** in simulation, the error model's fix (new steps/mm factors plus a work offset) cuts the position error across the whole work area from 0.172 mm to **0.025 mm**, against 0.073 mm for the usual "shift the offset" fix. Its 95% intervals hold the true value 94–96% of the time over 2,000 random machines per layout, so a "within noise, leave it" verdict can be trusted. Not yet checked on a real machine. [Details below.](#measured-results)

![Position error after each fix, and how often the 95% intervals hold the truth](docs/results.png)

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
  repeatability_mm: null            # encoder noise (1 sigma); sharpens the error model's intervals
```

A retry doesn't just resend the same move: GRBL believes it's already at the target, so an identical `G1` would not move the axis at all. Instead the calibrator retreats by `retry_backoff_mm` and approaches the target again from the same side, which also takes backlash out of the reading.

Positions are compared in **work coordinates** (the frame the `G1 X.. Y..` targets are written in). GRBL's status report gives machine coordinates plus a work offset (`WCO`), and the controller converts between them, so a non-zero `G54` offset doesn't show up as a fake calibration error. Both `$10` report modes (MPos or WPos) are handled.

Backends:
- `SimulatedEncoder` — returns commanded position + gaussian noise (for tests, demos, and dry-runs), optionally with a simulated miscalibrated machine (`drift_*_mm`, `scale_*_pct`, `squareness_error_deg`). On real hardware it verifies nothing, so the CLI warns loudly if the config still says `type: "simulated"`.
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

The signed mean shows that something is off, but not what: a shifted fixture and a wrong steps/mm setting both move it. The error model below separates them.

## Diagnosing the machine: steps/mm, squareness, offset

After every run with the encoder on, the calibrator fits a straight-line (affine) model from where GRBL thinks the tool is to where the encoder says it is, and turns it into fixes:

| Term | What it means | What to do |
|---|---|---|
| Scale error per axis | The axis travels too far or too short | Multiply `$100` / `$101` (steps/mm) by the printed factor |
| Squareness | X and Y are not at 90° | Mechanical: adjust the gantry |
| Offset at work zero | The whole pattern is shifted | Shift the `G54` work offset |
| Residual | What a straight-line model can't explain | Large values point at backlash or a missed step |

Each estimate has a 95% interval. If the interval includes zero, the run says "within noise" and recommends leaving the setting alone, so you don't "fix" the encoder's noise. Set `encoder.repeatability_mm` (encoder noise, from its datasheet or repeated readings) for steady intervals; without it the noise is estimated from the fit, and with 4 points that estimate swings a lot.

A simulated machine with X +0.4% too long (`encoder.simulated.scale_x_pct: 0.4`, noise 0.02 mm, `repeatability_mm: 0.02`):

```
  error model (fit on 4 points, residual rms 0.003 mm):
    X scale +0.389% ± 0.101%  -> multiply $100 by 0.99613
    Y scale +0.076% ± 0.101%  -> within noise, leave $101 as is
    squareness +0.0305 ± 0.0814 deg (+0.053 mm per 100 mm)  -> within noise
    offset at work zero X -0.000 Y -0.006 mm
```

The model and its intervals are also in the JSON report under `summary.error_model`.

### Measured results

`python scripts/evaluate_error_model.py` runs the real calibration sequence against the simulator thousands of times, with known machine errors added, and checks the diagnosis against the truth. Full numbers: [`results/error_model_eval.json`](results/error_model_eval.json).

**1. Does the fix work?** One machine with X +0.30%, Y −0.25%, squareness +0.05°, offset (+0.05, −0.04) mm, encoder noise 0.01 mm. Calibrated on the 4 corners, then judged on a 7 × 7 grid across the whole 59 × 59 mm area, i.e. mostly on points the calibration never visited:

| Fix applied | Mean error | Max error |
|---|---|---|
| None | 0.172 mm | 0.257 mm |
| Shift the work offset by the mean delta (the old summary's hint) | 0.073 mm | 0.136 mm |
| Error model: steps/mm factors + work offset | **0.025 mm** | **0.056 mm** |

The mean delta read the scale errors as a +0.11 / −0.11 mm fixture shift; the real offset was +0.05 / −0.04. What is left after the model's fix is almost all the 0.05° squareness, which firmware can't correct.

**2. How accurate, and can the intervals be trusted?** 2000 random machines per row (scale ±0.5%, squareness ±0.2°, offset ±0.1 mm):

| Layout | Noise known? | Encoder noise | Scale error (95th pct) | Interval (median) | Interval coverage | False alarms on a perfect machine |
|---|---|---|---|---|---|---|
| 4 corners | no | 0.005 mm | 0.026% | ±0.046% | 95.2% | 5.2% |
| 4 corners | no | 0.010 mm | 0.050% | ±0.091% | 95.3% | 4.3% |
| 4 corners | no | 0.020 mm | 0.101% | ±0.178% | 94.2% | 5.8% |
| 4 corners | yes | 0.010 mm | 0.051% | ±0.050% | 94.7% | 5.6% |
| 3 × 3 grid | no | 0.010 mm | 0.040% | ±0.045% | 95.1% | 5.7% |

- The 95% intervals hold the true value 94–96% of the time, and a perfect machine is flagged about 5% of the time: the intervals mean what they say.
- With 4 points, scale is known to about ±0.05% at 0.01 mm encoder noise (±0.02 mm over the 39 mm span).
- Knowing the encoder noise, or using 9 points instead of 4, roughly halves the interval width.

The figure at the top of this page shows these results; `docs/make_results_figure.py` redraws it from the JSON.

Limits: the simulated errors are linear (scale, squareness, offset). Backlash, nonlinear lead-screw error and thermal drift are not modelled; they show up as residual. Not yet checked on a real machine.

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

# Measure how well the error model diagnoses a miscalibrated machine (~10 s):
python scripts/evaluate_error_model.py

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
pip install -r requirements-dev.txt
pytest
```

85 tests, no serial hardware required. They cover the GRBL protocol (informational lines, `error`/`ALARM` replies, timeouts, sub-states, `WCO`/`WPos` handling), the sequence on a simulator that boots in the alarm lock and has a work offset, the back-off retry, config validation, the report format, the error model (exact recovery without noise, rotation, interval coverage, degenerate layouts), and the CLI end to end in simulator and dry-run modes.

## Development

```bash
pip install -r requirements-dev.txt
pytest --cov                # tests with a coverage report (about 93%)
ruff check . && ruff format --check .
mypy
pre-commit install          # optional: run Ruff on every commit
```

CI runs lint, format and type checks, then the tests with coverage on Python 3.10, 3.11 and 3.12, plus a simulator run, the dry-run plan and a quick error model evaluation, for every pull request.

## Project layout

```
cnc-calibrator/
├── config/calibration.yaml    # 4 elements + machine, encoder and output settings
├── scripts/calibrate.py       # CLI entry point (config loading, exit codes, summary)
├── scripts/evaluate_error_model.py  # Monte Carlo check of the error model
├── results/error_model_eval.json    # its latest output
├── docs/                      # results.png and the script that draws it
├── src/
│   ├── grbl.py                # serial GRBL protocol
│   ├── calibrator.py          # 4-element sequence, retries, report + stats
│   ├── encoder.py             # external encoder backends + tolerance check
│   ├── error_model.py         # fit scale / squareness / offset with 95% intervals
│   ├── dry_run.py             # prints the G-code plan without hardware
│   └── simulator.py           # in-process fake GRBL for testing
├── tests/                     # pytest suite (simulator + scripted serial)
├── logs/calibration.log       # runtime log (gitignored)
├── output/positions.json      # calibration report, plus positions.csv (gitignored)
├── requirements.txt           # runtime dependencies
├── requirements-dev.txt       # tests, lint, type checks
└── pyproject.toml             # package, Ruff, pytest, coverage and mypy settings
```

## Author

**Dmitrii Shurkhai** — Manufacturing Data Scientist / Laseronics LLC

## License

[MIT](LICENSE)
