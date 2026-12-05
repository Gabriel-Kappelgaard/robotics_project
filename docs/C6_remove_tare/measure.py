#!/usr/bin/env python3
"""C6: measure the strain gauge for 10 s at rest and analyse it.

    python3 docs/C6_remove_tare/measure.py LABEL [-d 10]

Put the robot in the pose by hand first and keep it still. LABEL, e.g.:
    zero_empty / zero_rod      gauge axis horizontal, firmware F_OFFSET = 0
    check_empty_down ...       after flashing the values: corrected should be ~0
    warmup  -d 900             right after power-on

Records /arduino_force_raw and /arduino_force (arduino_bridge must run), saves
data/<time>_<LABEL>.csv and plots/<time>_<LABEL>.png, then prints:
    this run:   mean, noise sigma, n;  F_OFFSET = raw mean x F_CAL_FACTOR;
                corrected PASS if |mean| < 0.1 N
    all runs with this LABEL:  mean of the means, sigma between runs (repeatability)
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

F_CAL_FACTOR = -20934.0   # counts/N, as in the firmware (C1)
PASS_N = 0.1              # |corrected| at rest (2 % of THRESHOLD 5 N)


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

    (t, raw), (tc, cor) = data["/arduino_force_raw"], data["/arduino_force"]
    if len(raw) < 2:
        sys.exit("no force data (arduino_bridge running?)")
    print(f"\n{name}  n {len(raw)} ({len(raw) / args.duration:.1f} Hz)")
    print(f"raw       mean {raw.mean():+.4f} N, noise σ {1000 * raw.std(ddof=1):.1f} mN, "
          f"drift (last − first 2 s) {1000 * (raw[t > t[-1] - 2].mean() - raw[t < 2].mean()):+.1f} mN")
    print(f"          -> F_OFFSET = {round(raw.mean() * F_CAL_FACTOR)} counts  (only valid with F_OFFSET = 0 flashed)")
    ok = "PASS" if abs(cor.mean()) < PASS_N else "FAIL"
    print(f"corrected mean {cor.mean():+.4f} N, noise σ {1000 * cor.std(ddof=1):.1f} mN  ({ok} if this is a check run)")

    # all runs with this label: repeatability
    means = [np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)[:, 1].mean()
             for f in sorted(D.glob(f"data/*_{args.label}.csv"))
             if f.stem.split("_", 1)[1] == args.label]
    if len(means) > 1:
        m = np.array(means)
        print(f"\nall {len(m)} '{args.label}' runs: raw mean {m.mean():+.4f} N, "
              f"repeatability σ {1000 * m.std(ddof=1):.1f} mN, range {1000 * np.ptp(m):.1f} mN "
              f"-> F_OFFSET = {round(m.mean() * F_CAL_FACTOR)} counts")

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 3.5), gridspec_kw={"width_ratios": [2, 1]})
    a1.plot(t, raw, lw=1, label=f"raw, mean {raw.mean():+.3f} N")
    a1.plot(tc, cor, lw=1, label=f"corrected, mean {cor.mean():+.3f} N")
    a1.set(title=name, xlabel="s", ylabel="N")
    a1.legend(fontsize=8)
    a2.hist(1000 * (raw - raw.mean()), bins=np.arange(-35, 36, 10), color="#2a6fdb")
    a2.set(title=f"raw − mean, σ {1000 * raw.std(ddof=1):.1f} mN", xlabel="mN", ylabel="samples")
    fig.tight_layout()
    fig.savefig(D / "plots" / f"{name}.png", dpi=120)
    print(f"plot: {D / 'plots' / name}.png")


if __name__ == "__main__":
    main()
