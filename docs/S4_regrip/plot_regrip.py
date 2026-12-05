#!/usr/bin/env python3
"""
S4 plots from the main.py run logs (docs/Y1_full_cycle/data/<run>/).

    python3 docs/S4_regrip/plot_regrip.py

plots/empty_check_peaks.png  peak |force| over the first 25 mm of every
    regrip push, all runs: gripped vs empty, with EMPTY_BELOW (0.5 N; was 1.5 N).
plots/regrip_pushes_<run>.png  |force| vs push distance for each insert of
    one DONE run, first 25 mm shaded, the empty push highlighted.
"""
import re
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from plot_cycle import load_cycle  # noqa: E402

DATA = ROOT / "docs/Y1_full_cycle/data"
OUT = Path(__file__).parent / "plots"
RUN = "20261205-214038_log_check"  # Y2 final settings, DONE 74 s
EMPTY_AFTER_MM, EMPTY_BELOW, OLD_EMPTY_BELOW = 25, 0.5, 1.5
PEAK = re.compile(r"regrip (\d+): insert.*?peak ([\d.]+) N.*?(rod gripped|gripper empty)")
# The rod end is always reached at regrip 5 (Y3 README). An "empty" before
# regrip 5 fired while the rod was still gripped (Y3 runs 21:53 and 22:03).
REAL_EMPTY_FROM = 5


def peaks():
    """Peak per regrip push: {"gripped", "empty", "false empty"} -> array of N."""
    out = {"gripped": [], "empty": [], "false empty": []}
    for ev in sorted(DATA.glob("*/events.csv")):
        for line in ev.read_text().splitlines():
            m = PEAK.search(line)
            if not m:
                continue
            regrip, peak, said = int(m[1]), float(m[2]), m[3]
            if said == "rod gripped":
                out["gripped"].append(peak)
            else:
                out["empty" if regrip >= REAL_EMPTY_FROM else "false empty"].append(peak)
    return {k: np.array(v) for k, v in out.items()}


def plot_peaks():
    p = peaks()
    rng = np.random.default_rng(0)
    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    for i, (k, v) in enumerate(p.items()):
        ax.scatter(i + rng.uniform(-0.15, 0.15, v.size), v, label=f"{k} (n={v.size})")
    ax.axhline(EMPTY_BELOW, color="k", label=f"EMPTY_BELOW {EMPTY_BELOW} N")
    ax.axhline(OLD_EMPTY_BELOW, color="k", ls="--", label=f"old {OLD_EMPTY_BELOW} N")
    ax.set_xticks(range(3), ["gripped", "empty\n(rod end)", "false empty\n(still gripped)"])
    ax.set_ylabel(f"peak |force| over first {EMPTY_AFTER_MM} mm [N]")
    ax.set_yscale("log")
    ax.set_title("Empty check, all runs: gripped and empty overlap below 1 N", fontsize=10)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "empty_check_peaks.png", dpi=120)
    return p


def plot_run():
    run = load_cycle(DATA / RUN)
    t = run["ticks"]
    pushing = t["state"] == "PUSH"
    inserts = [n for n in dict.fromkeys(t["step_name"][pushing]) if n.endswith("insert")]
    empty_step = next(e["step_name"] for e in run["events"] if "gripper empty" in e["text"])
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for name in inserts:
        sel = t["step_name"] == name
        y, f = t["y"][sel], np.abs(t["force"][sel])
        pushed = (y[0] - y) * 1000
        empty = name == empty_step
        ax.plot(pushed, f, lw=2.5 if empty else 1,
                label=name.replace("rod 1: ", "") + (" (empty)" if empty else ""))
    ax.axvspan(0, EMPTY_AFTER_MM, color="grey", alpha=0.15, label=f"empty check, first {EMPTY_AFTER_MM} mm")
    ax.axhline(EMPTY_BELOW, color="k", lw=0.8, label=f"EMPTY_BELOW {EMPTY_BELOW} N")
    ax.set_xlabel("push distance [mm]")
    ax.set_ylabel("|force| corrected [N]")
    ax.set_title(f"Regrip pushes, run {RUN[9:15]} (DONE)")
    ax.legend(fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(OUT / f"regrip_pushes_{RUN[9:15]}.png", dpi=120)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    p = plot_peaks()
    plot_run()
    for k, v in p.items():
        print(f"{k}: n={v.size} min={v.min():.2f} median={np.median(v):.2f} max={v.max():.2f} N")
