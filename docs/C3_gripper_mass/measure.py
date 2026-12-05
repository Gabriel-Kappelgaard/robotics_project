#!/usr/bin/env python3
"""C3: mass below the gauge from 10 s with the gauge axis down and 10 s up.

    python3 docs/C3_gripper_mass/measure.py empty|rod [-d 10]

Prompts you to turn the robot (by hand / pendant) gauge axis DOWN, measures,
then UP, measures (arduino_bridge must run). The offset cancels:
    m = |F_down − F_up| / 2g        (raw force means)
Saves data/<time>_<LABEL>_down.csv / _up.csv and appends the pair to
data/masses.csv, plots plots/<time>_<LABEL>.png, then prints this pair and
all pairs so far: mean, repeatability σ, max deviation (pass ±5 %), and
ROD_MASS = rod − empty once both exist.
"""
import argparse
import sys
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

D = Path(__file__).parent
sys.path.insert(0, str(D.parents[1] / "tools"))
from force_at_rest import TOPICS, TopicRecorder, record, save  # noqa: E402

G = 9.80665
PASS_PCT = 5.0
MASSES = D / "data/masses.csv"


def main():
    p = argparse.ArgumentParser()
    p.add_argument("label", choices=["empty", "rod"])
    p.add_argument("-d", "--duration", type=float, default=10.0, help="seconds per pose (default 10)")
    args = p.parse_args()

    rec = TopicRecorder(TOPICS)
    stamp = f"{datetime.now():%Y%m%d-%H%M%S}_{args.label}"
    F, curves = {}, {}
    for pose in ("down", "up"):
        input(f"Turn the gauge axis {pose.upper()}, keep still, press Enter ")
        data = record(rec, args.duration)
        save(data, D / "data" / f"{stamp}_{pose}.csv")
        t, raw = data["/arduino_force_raw"]
        if len(raw) < 2:
            sys.exit("no force data (arduino_bridge running?)")
        F[pose], curves[pose] = raw.mean(), (t, raw)
        print(f"  {pose}: raw mean {raw.mean():+.4f} N, σ {1000 * raw.std(ddof=1):.1f} mN, n {len(raw)}")
    rec.stop()

    m = abs(F["down"] - F["up"]) / (2 * G)
    se = np.hypot(*(c[1].std(ddof=1) / np.sqrt(len(c[1])) for c in curves.values())) / (2 * G)
    print(f"\nm = {1000 * m:.1f} g  (noise ±{2000 * se:.2f} g, 2σ);  offset (down + up)/2 = "
          f"{(F['down'] + F['up']) / 2:+.4f} N")
    new = not MASSES.exists()
    with open(MASSES, "a") as f:
        if new:
            f.write("run,label,F_down_N,F_up_N,m_kg\n")
        f.write(f"{stamp},{args.label},{F['down']:.4f},{F['up']:.4f},{m:.5f}\n")

    # all pairs so far
    rows = np.genfromtxt(MASSES, delimiter=",", names=True, dtype=None, encoding=None, ndmin=1)
    mean = {}
    for lab in ("empty", "rod"):
        v = rows["m_kg"][rows["label"] == lab]
        if len(v):
            mean[lab] = v.mean()
            sd = v.std(ddof=1) if len(v) > 1 else float("nan")
            dev = 100 * np.abs(v - v.mean()).max() / v.mean()
            print(f"{lab:5s}: {len(v)} pairs, mean {1000 * v.mean():.1f} g, repeatability σ {1000 * sd:.1f} g, "
                  f"max dev {dev:.1f} % -> {'PASS' if dev < PASS_PCT else 'FAIL'} (±{PASS_PCT:g} %)")
    if "empty" in mean:
        print(f"-> GRIPPER_MASS = {mean['empty']:.3f} kg")
    if len(mean) == 2:
        print(f"-> ROD_MASS     = {mean['rod'] - mean['empty']:.3f} kg")

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 3.5))
    for pose, (t, raw) in curves.items():
        a1.plot(t, raw, lw=1, label=f"{pose}: {raw.mean():+.3f} N")
    a1.set(title=f"{stamp}: m = {1000 * m:.1f} g", xlabel="s", ylabel="raw N")
    a1.legend(fontsize=8)
    for lab, c in (("empty", "#2a6fdb"), ("rod", "#e07b39")):
        v = 1000 * rows["m_kg"][rows["label"] == lab]
        if len(v):
            a2.plot(np.arange(1, len(v) + 1), v, "o", color=c, label=lab)
            a2.axhspan(v.mean() * (1 - PASS_PCT / 100), v.mean() * (1 + PASS_PCT / 100), color=c, alpha=0.08)
    a2.set(title=f"m per pair (band ±{PASS_PCT:g} % of mean)", xlabel="pair", ylabel="g")
    a2.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(D / "plots" / f"{stamp}.png", dpi=120)
    print(f"plot: {D / 'plots' / stamp}.png")


if __name__ == "__main__":
    main()
