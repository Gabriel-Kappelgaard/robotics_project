"""C1: known-weight spot check + repeatability from P1 run folders.

Each run: weight off -> on -> off (raw force, /arduino_force_raw).
Step = mean(on) - mean(off); on = samples more than half the expected force
away from the start. Push reads positive, a hanging weight (pull) negative.

    python3 docs/C1_force_units/analyse_runs.py --mass-g 500 docs/C1_force_units/data/*weight*
    python3 docs/C1_force_units/analyse_runs.py --noise docs/C1_force_units/data/*rest*
"""
import argparse
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from plot_run import load_run  # noqa: E402

G = 9.80665
D = Path(__file__).parent
EDGE = 3  # samples dropped next to each on/off change (hand still moving)


def raw(run):
    c = load_run(run)["topics"]["arduino_force_raw"]
    return c["t"], c["data"].astype(float) * 1000  # N -> mN (runs before C1 were mN already)


def trim(mask):
    """Drop EDGE samples on both sides of every change in mask."""
    keep = mask.copy()
    for i in np.flatnonzero(np.diff(mask.astype(int))):
        keep[max(0, i - EDGE + 1):i + EDGE + 1] = False
    return keep


def spot(runs, mass_g):
    ref = mass_g * 1e-3 * G * 1e3  # mN
    steps, sds = [], []
    for r in runs:
        t, f = raw(r)
        on = abs(f - f[:5].mean()) > ref / 2
        a, b = f[trim(on) & on], f[trim(on) & ~on]
        steps.append(abs(a.mean() - b.mean()))
        sign = "push +" if a.mean() > b.mean() else "pull −"
        sds.append(np.hypot(a.std(ddof=1) / np.sqrt(len(a)), b.std(ddof=1) / np.sqrt(len(b))))
        print(f"{Path(r).name}: step {steps[-1]:.0f} mN, {sign} ({len(a)} on, {len(b)} off)")
    steps, sds = np.array(steps), np.array(sds)
    err = (steps - ref) / ref * 100
    rep = steps.std(ddof=1) if len(steps) > 1 else np.nan
    print(f"reference {ref:.0f} mN | mean {steps.mean():.0f} mN, error {err.mean():+.2f} % "
          f"(pass ±2 %) | repeatability σ {rep:.1f} mN ({rep / ref * 100:.2f} %), n={len(steps)}")
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.errorbar(range(1, len(steps) + 1), err, yerr=2 * sds / ref * 100, fmt="o", color="#2a6fdb",
                capsize=3)
    ax.axhspan(-2, 2, color="#2a6fdb", alpha=0.08, label="pass ±2 %")
    ax.axhline(0, color="#888", lw=1)
    ax.set(title=f"Known weight {mass_g:g} g: measured vs mass·g", xlabel="Run",
           ylabel="Error (%), bars ±2σ of the mean")
    ax.legend(frameon=False)
    ax.grid(color="#ddd")
    fig.tight_layout()
    fig.savefig(D / f"plots/spot_{mass_g:g}g.png", dpi=120)


def noise(runs):
    fig, ax = plt.subplots(figsize=(6, 4))
    sig = []
    for r in runs:
        t, f = raw(r)
        d = f - f.mean()
        sig.append(d.std(ddof=1))
        print(f"{Path(r).name}: σ {d.std(ddof=1):.1f} mN, drift {np.polyfit(t, f, 1)[0]:.2f} mN/s, "
              f"rate {(len(t) - 1) / (t[-1] - t[0]):.1f} Hz")
        ax.hist(d, bins=15, histtype="step", lw=2, label=Path(r).name)
    if len(sig) > 1:
        print(f"repeatability: σ per run {np.mean(sig):.1f} ± {np.std(sig, ddof=1):.1f} mN, n={len(sig)}")
    ax.set(title="Raw force at rest", xlabel="Reading − mean (mN)", ylabel="Count")
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(D / "plots/noise_at_rest.png", dpi=120)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("runs", nargs="+")
    p.add_argument("--mass-g", type=float, help="known weight (spot check)")
    p.add_argument("--noise", action="store_true", help="noise at rest")
    a = p.parse_args()
    noise(a.runs) if a.noise else spot(a.runs, a.mass_g)
