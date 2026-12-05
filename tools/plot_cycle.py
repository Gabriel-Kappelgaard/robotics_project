#!/usr/bin/env python3
"""
Plot main.py run logs (waypoints.py log_dir, docs/Y1_full_cycle) and
summarise them.

    python3 tools/plot_cycle.py docs/Y1_full_cycle/data/*

Per run folder: cycle.png, one panel per insert step: |force| (corrected,
raw) and push speed vs TCP y, with the zone bounds (dashed) and the zone's
threshold / contact (steps). Dots = new force samples (~10 Hz).
For all runs: summary.csv next to the run folders (also printed).

Own analysis: load_cycle(run_dir) -> {"meta", "ticks", "events"}; ticks are
{column: array} (numbers as float, empty = nan; step_name / state as str).
"""
import argparse
import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

TEXT_COLS = ("step_name", "state")
GAP_S = 0.05   # robot timestamp gap = RTDE pause (as in P1)


def load_cycle(run_dir):
    run_dir = Path(run_dir)
    meta = json.loads((run_dir / "meta.json").read_text())
    with open(run_dir / "ticks.csv") as f:
        rows = list(csv.DictReader(f))
    ticks = {}
    for k in rows[0]:
        vals = [r[k] for r in rows]
        ticks[k] = (np.array(vals) if k in TEXT_COLS
                    else np.array([float(v) if v != "" else np.nan for v in vals]))
    events = []
    if (run_dir / "events.csv").exists():
        with open(run_dir / "events.csv") as f:
            events = list(csv.DictReader(f))
    return {"meta": meta, "ticks": ticks, "events": events}


def insert_steps(run):
    """[(step number, name, zones, row mask)] for insert steps that pushed."""
    tk, out = run["ticks"], []
    for i, st in enumerate(run["meta"]["steps"], 1):
        mask = (tk["step"] == i) & ~np.isnan(tk["peak"])
        if st.get("insert") and mask.any():
            out.append((i, st["name"], st.get("zones", []), mask))
    return out


def plot(run_dir, run):
    tk, steps = run["ticks"], insert_steps(run)
    if not steps:
        return
    fig, axes = plt.subplots(len(steps), 1, figsize=(10, 2.6 * len(steps)),
                             squeeze=False)
    for ax, (i, name, zones, m) in zip(axes[:, 0], steps):
        y = tk["y"][m] * 1000
        new = m & (tk["force_age"] < 0.02)   # tick right after a sample
        ax.plot(y, np.abs(tk["force"][m]), color="C0", lw=1, label="|force|")
        ax.plot(tk["y"][new] * 1000, np.abs(tk["force"][new]), ".", color="C0", ms=3)
        ax.plot(y, np.abs(tk["force_raw"][m]), color="C0", lw=0.6, alpha=0.4, label="|raw|")
        ax.step(y, tk["threshold"][m], color="C3", lw=1, where="post", label="threshold")
        ax.step(y, tk["contact"][m], color="C1", lw=1, where="post", label="contact")
        for z in zones:
            ax.axvline(z["until_y"] * 1000, color="grey", ls="--", lw=0.8)
        ax.set_ylabel("|force| (N)")
        sp = ax.twinx()
        sp.plot(y, np.abs(tk["vy"][m]) * 1000, color="C2", lw=0.8)
        sp.set_ylabel("|vy| (mm/s)", color="C2")
        peak = np.nanmax(np.abs(tk["force"][m]))
        n_search = int(np.nanmax(tk["search"][m]))
        ax.set_title(f"step {i}: {name}  (peak {peak:.2f} N, last search offset {n_search})",
                     fontsize=9)
        ax.invert_xaxis()      # push direction: y decreasing, left to right
    axes[0, 0].legend(fontsize=7, loc="upper left")
    axes[-1, 0].set_xlabel("TCP y, base_link (mm)")
    ok = run["meta"]["end_state"] == "DONE"
    fig.suptitle(f'{Path(run_dir).name}: {run["meta"]["end_state"]}',
                 color="black" if ok else "red")
    fig.tight_layout()
    fig.savefig(Path(run_dir) / "cycle.png", dpi=110)
    plt.close(fig)


def summary(run_dir, run):
    tk, ev = run["ticks"], run["events"]
    t = tk["t"]
    texts = [e["text"] for e in ev]
    empty = [e["step_name"] for e in ev if "gripper empty" in e["text"]]
    final = [s for s in texts if s.startswith("inserted after")]
    fy = fd = ""
    if final:
        g = re.search(r"y=([-\d.]+) m, distance=([-\d.]+)", final[-1])
        if g:
            fy, fd = g.group(1), g.group(2)
    peaks = [f"{np.nanmax(np.abs(tk['force'][m])):.2f}" for *_, m in insert_steps(run)]
    faults = [s for s in texts if s.startswith("FAULT")]
    return {
        "run": Path(run_dir).name,
        "end_state": run["meta"]["end_state"],
        "cycle_s": f"{t[-1] - t[0]:.1f}",
        "empty_at": empty[0] if empty else "",
        "final_y_m": fy, "final_distance_mm": fd,
        "contacts": sum(s.startswith("contact at") for s in texts),
        "search_offsets": sum(s.startswith("search offset") for s in texts),
        "force_stops": sum(s.startswith("stopped:") for s in texts),
        "insert_peaks_N": " ".join(peaks),
        "rtde_pauses": int(np.sum(np.diff(t) > GAP_S)),
        "fault": faults[0] if faults else "",
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    args = ap.parse_args()
    rows = []
    for d in sorted(args.runs):
        if not all((Path(d) / f).exists() for f in ("ticks.csv", "meta.json")):
            continue  # no log, or cut short (e.g. laptop slept)
        run = load_cycle(d)
        plot(d, run)
        rows.append(summary(d, run))
    if not rows:
        print("no run folders with ticks.csv")
        return
    out = Path(sorted(args.runs)[0]).parent / "summary.csv"
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(", ".join(f"{k}={v}" for k, v in r.items() if v != ""))
    print(f"-> {out}")


if __name__ == "__main__":
    main()
