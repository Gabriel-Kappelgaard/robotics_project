#!/usr/bin/env python3
"""C3: measure the strain gauge for 10 s and give the mass hanging on it.

    python3 docs/C3_gripper_mass/measure.py LABEL [-d 10]

Hold the gauge axis vertical and still (you set the pose). LABEL, e.g. empty / rod.
Needs the C6 zero (F_OFFSET) flashed and arduino_bridge running.
Saves data/<time>_<LABEL>.csv and plots/<time>_<LABEL>.png, prints
raw mean, noise and m = |raw mean| / g.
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


def main():
    p = argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("-d", "--duration", type=float, default=10.0, help="seconds (default 10)")
    args = p.parse_args()

    rec = TopicRecorder(TOPICS)
    print(f"measuring {args.duration:.0f} s, keep the robot still ...")
    data = record(rec, args.duration)
    rec.stop()
    name = f"{datetime.now():%Y%m%d-%H%M%S}_{args.label}"
    save(data, D / "data" / f"{name}.csv")

    t, raw = data["/arduino_force_raw"]
    if len(raw) < 2:
        sys.exit("no force data (arduino_bridge running?)")
    m = abs(raw.mean()) / G
    print(f"\n{name}  n {len(raw)} ({len(raw) / args.duration:.1f} Hz)")
    print(f"raw mean {raw.mean():+.4f} N, noise σ {1000 * raw.std(ddof=1):.1f} mN")
    print(f"-> m = {1000 * m:.1f} g")

    fig, ax = plt.subplots(figsize=(8, 3.5))
    ax.plot(t, raw, lw=1, label=f"raw, mean {raw.mean():+.3f} N")
    ax.set(title=f"{name}: m = |raw| / g = {1000 * m:.1f} g", xlabel="s", ylabel="N")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(D / "plots" / f"{name}.png", dpi=120)
    print(f"plot: {D / 'plots' / name}.png")


if __name__ == "__main__":
    main()
