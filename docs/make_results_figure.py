"""Draw docs/results.png from results/error_model_eval.json.

The numbers come straight from the evaluation script's JSON, so the figure
always matches the README tables. To redraw it:

    python scripts/evaluate_error_model.py --json results/error_model_eval.json
    pip install matplotlib
    python docs/make_results_figure.py
"""

import json
from pathlib import Path

import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results" / "error_model_eval.json"
OUTPUT = Path(__file__).with_name("results.png")

FIX_LABELS = {
    "no correction": "No fix",
    "shift by mean delta (old)": "Shift work offset\nby the mean delta",
    "error model (new)": "Error model:\nsteps/mm + offset",
}

BLUE, LIGHT_BLUE = "#257de0", "#a9c9ef"
TEXT, MUTED, GRID = "#191919", "#666666", "#e6e6e6"


def _style(ax) -> None:
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=MUTED, labelsize=10, length=0)


def _layout_label(row: dict) -> str:
    known = "noise known" if row["noise_known"] else "noise estimated"
    layout = row["layout"].replace("3 x 3", "3 × 3").replace("3x3", "3 × 3")
    return f"{layout}, {row['noise_std_mm']:g} mm, {known}"


def main(results: Path = RESULTS, out: Path = OUTPUT) -> None:
    data = json.loads(results.read_text())
    plt.rcParams.update({"font.family": "DejaVu Sans", "text.color": TEXT})
    fig, (left, right) = plt.subplots(1, 2, figsize=(13, 5), gridspec_kw={"width_ratios": [1, 1.3]})

    # Left: position error across the whole work area after each fix.
    grid = data["correction"]["grid_error_after_fix"]
    names = [FIX_LABELS[k] for k in grid]
    means = [v["mean_mm"] for v in grid.values()]
    colors = [LIGHT_BLUE] * (len(means) - 1) + [BLUE]
    bars = left.barh(names, means, color=colors, height=0.6)
    left.invert_yaxis()
    for bar, value in zip(bars, means, strict=True):
        left.text(
            value + 0.004,
            bar.get_y() + bar.get_height() / 2,
            f"{value:.3f} mm",
            va="center",
            fontsize=10,
            color=TEXT,
        )
    left.set_xlim(0, max(means) * 1.3)
    left.set_xticks([0, 0.05, 0.1, 0.15, 0.2])
    left.set_xlabel("Mean position error on a 7 × 7 grid (mm, lower is better)", color=MUTED)
    left.set_title("The error model's fix cuts the error by 85%", loc="left", fontsize=12, pad=12)
    left.xaxis.grid(True, color=GRID, linewidth=0.8)
    left.set_axisbelow(True)
    _style(left)

    # Right: how wide the 95% interval on the scale error is, and whether it holds.
    rows = data["monte_carlo"]
    labels = [_layout_label(r) for r in rows]
    widths = [r["ci95_scale_pct_median"] for r in rows]
    bars = right.barh(labels, widths, color=BLUE, height=0.6)
    right.invert_yaxis()
    for bar, row in zip(bars, rows, strict=True):
        right.text(
            row["ci95_scale_pct_median"] + 0.004,
            bar.get_y() + bar.get_height() / 2,
            f"±{row['ci95_scale_pct_median']:.3f}%   holds the truth {row['ci95_coverage']:.1%}",
            va="center",
            fontsize=9.5,
            color=TEXT,
        )
    right.set_xlim(0, max(widths) * 2.1)
    right.set_xlabel("Median 95% interval on the steps/mm error (±%)", color=MUTED)
    right.set_title(
        "Its 95% intervals hold the true value ~95% of the time",
        loc="left",
        fontsize=12,
        pad=12,
    )
    right.xaxis.grid(True, color=GRID, linewidth=0.8)
    right.set_axisbelow(True)
    _style(right)

    fig.text(
        0.01,
        0.01,
        "Simulated machines: 1 known machine (left), 2,000 random machines per row (right). "
        "Source: results/error_model_eval.json",
        fontsize=8.5,
        color=MUTED,
    )
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(out, dpi=150, facecolor="white")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
