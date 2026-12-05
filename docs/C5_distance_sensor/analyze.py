#!/usr/bin/env python3
"""C5: fit all measure.py points against the robot, report error / noise / repeatability, plot.

    python3 docs/C5_distance_sensor/analyze.py [--fit-from 75]

--fit-from: fit only points with label (mm) >= this; the rest are still shown
(the HC-SR04 reads long close in, see README).

Reference = robot TCP y from data/points.csv (the ruler value is only the label;
user 2026-12-05: trust the robot, not the ruler). The robot moves along y and the
sensor aims along +y, so the distance changes by −Δy:
    −y_mm = a * echo_us + c        (least squares over the points)
The robot gives no absolute zero (c = −target y), so the bridge uses
    dist_scale = a / 1000 (m/us),  dist_offset = 0  (zero echo time = zero distance).
Per label (same distance, re-approached):
    error      fitted − robot, mean over runs
    noise σ    within a run (mean of the run σ)
    repeat σ   between run means
    ±2σ        2 * sqrt(noise² + repeat²), one reading
"""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

D = Path(__file__).parent


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--fit-from", type=float, default=0.0, help="fit labels >= this (mm)")
    args = p.parse_args()
    runs = defaultdict(list)   # label -> [(robot −y mm, echo_us array)]
    with (D / "data" / "points.csv").open() as f:
        for row in csv.DictReader(f):
            if not row["robot_y_m"]:
                print(f"skip {row['file']}: no robot y")
                continue
            us = np.loadtxt(D / "data" / row["file"], delimiter=",", skiprows=1, ndmin=2)[:, 1]
            runs[row["true_mm"]].append((-1000 * float(row["robot_y_m"]), us))
    pts = [(ref, us) for rs in runs.values() for ref, us in rs]
    fit = [(ref, us) for lab, rs in runs.items() if float(lab) >= args.fit_from for ref, us in rs]
    if len(fit) < 2:
        raise SystemExit("need ≥ 2 points with robot y (measure.py)")

    ref = np.array([r for r, _ in fit])
    means = np.array([us.mean() for _, us in fit])
    a, c = np.polyfit(means, ref, 1)
    print(f"fit: −y_mm = {a:.5f} * echo_us {c:+.2f}   ({2000 * a:.1f} m/s)")
    print(f"  -> arduino_bridge: dist_scale {a / 1000:.4e}  dist_offset 0  "
          f"(target at robot y = {c / 1000:+.4f} m if zero echo = zero distance)\n")

    print(f"{'label':>6} {'robot −y':>8} {'runs':>4} {'error':>6} {'noise σ':>8} {'repeat σ':>8} {'±2σ':>5}   (mm)")
    rows = []
    for label, rs in sorted(runs.items(), key=lambda kv: kv[1][0][0]):
        errs = np.array([a * us.mean() + c - r for r, us in rs])
        noise = a * np.mean([us.std(ddof=1) for _, us in rs])
        rep = errs.std(ddof=1) if len(errs) > 1 else np.nan
        u2 = 2 * np.sqrt(noise**2 + np.nan_to_num(rep)**2)
        r_mean = np.mean([r for r, _ in rs])
        rows.append((r_mean, errs.mean(), u2, float(label)))
        print(f"{label:>6} {r_mean:8.1f} {len(rs):4d} {errs.mean():+6.2f} {noise:8.2f} {rep:8.2f} {u2:5.1f}")
    e = np.array([r[1] for r in rows if r[3] >= args.fit_from])
    print(f"\naccuracy (fitted labels >= {args.fit_from:g} mm): max |error| {np.abs(e).max():.2f} mm, "
          f"mean |error| {np.abs(e).mean():.2f} mm")

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4))
    r_, e_, u_, _ = np.array(rows).T
    a1.errorbar(r_, e_, yerr=u_, fmt="o", capsize=4, label="fitted − robot (±2σ)")
    a1.axhline(0, color="k", lw=0.5)
    a1.set(title=f"C5 distance error vs robot ({2000 * a:.0f} m/s)",
           xlabel="robot −y (mm)", ylabel="error (mm)")
    a1.legend(fontsize=8)
    noise_mm = np.concatenate([a * (us - us.mean()) for _, us in pts])
    a2.hist(noise_mm, bins=30, color="#2a6fdb")
    a2.set(title=f"reading − run mean, σ {noise_mm.std(ddof=1):.2f} mm", xlabel="mm", ylabel="samples")
    fig.tight_layout()
    (D / "plots").mkdir(exist_ok=True)
    fig.savefig(D / "plots" / "calibration.png", dpi=120)
    print(f"plot: {D / 'plots' / 'calibration.png'}")


if __name__ == "__main__":
    main()
