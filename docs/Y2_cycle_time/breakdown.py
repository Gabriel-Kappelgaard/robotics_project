#!/usr/bin/env python3
"""
Cycle-time breakdown of main.py run logs (Y2).

    python3 docs/Y2_cycle_time/breakdown.py <run_dir> [<run_dir> ...]

Prints seconds per category per run and writes plots/breakdown.png
(one bar group per category, one bar per run: before / after).
"""
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from plot_cycle import load_cycle  # noqa: E402

CATS = ["push", "search slides", "search settle", "gripper", "joint moves",
        "linear moves", "pauses / waits"]
COLORS = ["#257de0", "#f47230", "#00b894", "#f2a600"]   # dataviz palette, fixed order


def category(step, state):
    if step.get("gripper"):
        return "gripper" if state == "PAUSE" else "pauses / waits"
    if step.get("insert"):
        return {"PUSH": "push", "SHIFT": "search slides",
                "SETTLE": "search settle"}.get(state, "pauses / waits")
    if state == "MOVING":
        return "linear moves" if step.get("linear") else "joint moves"
    return "pauses / waits"


def breakdown(run_dir):
    run = load_cycle(run_dir)
    tk, steps = run["ticks"], run["meta"]["steps"]
    dt = np.diff(tk["t"], append=tk["t"][-1])
    out = defaultdict(float)
    for i, state, d in zip(tk["step"], tk["state"], dt):
        out[category(steps[int(i) - 1], state)] += d
    return out


def main():
    runs = [Path(d) for d in sys.argv[1:]]
    data = [breakdown(d) for d in runs]
    labels = [d.name[9:15] for d in runs]   # HHMMSS
    print(f'{"category":16s}' + "".join(f"{lb:>9s}" for lb in labels))
    for c in CATS + ["total"]:
        vals = [sum(b.values()) if c == "total" else b[c] for b in data]
        print(f"{c:16s}" + "".join(f"{v:9.1f}" for v in vals))

    fig, ax = plt.subplots(figsize=(8, 0.5 + 0.45 * len(CATS) * max(1, len(runs) / 2)))
    h = 0.8 / len(runs)
    y = np.arange(len(CATS))
    for k, (lb, b) in enumerate(zip(labels, data)):
        vals = [b[c] for c in CATS]
        ax.barh(y + k * h, vals, h * 0.9, color=COLORS[k % len(COLORS)],
                label=f"{lb} ({sum(b.values()):.0f} s)")
        for yy, v in zip(y + k * h, vals):
            ax.text(v + 0.3, yy, f"{v:.1f}", va="center", fontsize=8, color="#666666")
    ax.set_yticks(y + h * (len(runs) - 1) / 2, CATS)
    ax.invert_yaxis()
    ax.set_xlabel("time per cycle (s)")
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="x", color="#e6e6e6", lw=0.8)
    ax.set_axisbelow(True)
    ax.legend(frameon=False, loc="lower right")
    ax.set_title("Cycle time by category", loc="left")
    fig.tight_layout()
    out = Path(__file__).parent / "plots/breakdown.png"
    out.parent.mkdir(exist_ok=True)
    fig.savefig(out, dpi=120)
    print("wrote", out)


if __name__ == "__main__":
    main()
