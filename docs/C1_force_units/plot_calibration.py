"""C1: refit the earlier bench calibration (push) and plot it.

    python3 docs/C1_force_units/plot_calibration.py
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

G = 9.80665  # m/s^2, standard gravity
D = Path(__file__).parent
cal = np.genfromtxt(D / "data/earlier_calibration.csv", delimiter=",", names=True)
noise = np.loadtxt(D / "data/earlier_noise.csv", skiprows=1)

F = cal["actual_g"] * 1e-3 * G                       # N
(k, b), cov = np.polyfit(F, cal["counts"], 1, cov=True)
res_mN = (cal["counts"] - (k * F + b)) / k * 1e3
noise_mN = (noise - noise.mean()) / k * 1e3
s = noise_mN.std(ddof=1)
print(f"k = {k:.0f} ± {np.sqrt(cov[0, 0]):.0f} counts/N, offset {b:.0f} counts")
print(f"fit residual std {res_mN.std(ddof=2):.1f} mN, max {abs(res_mN).max():.1f} mN")
print(f"noise std {s:.1f} mN (n={len(noise)}), drift over run {noise_mN[-1] - noise_mN[0]:.1f} mN")

C, GRID = "#2a6fdb", "#dddddd"
fig, ax = plt.subplots(1, 3, figsize=(14, 4))
ax[0].plot(F, cal["counts"], "o", color=C, ms=6)
ax[0].plot(F, k * F + b, "-", color=C, lw=1, alpha=0.6)
ax[0].set(title=f"Fit: {k:.0f} counts/N", xlabel="Force from mass·g (N)", ylabel="HX711 counts")
ax[1].errorbar(F, res_mN, yerr=2 * s, fmt="o", color=C, ms=6, capsize=3)
ax[1].axhline(0, color="#888", lw=1)
ax[1].set(title="Residual (error bars: ±2σ noise)", xlabel="Force (N)", ylabel="Residual (mN)")
ax[2].hist(noise_mN, bins=8, color=C, rwidth=0.9)
ax[2].set(title=f"Noise at rest: σ = {s:.1f} mN, n = {len(noise)}", xlabel="Reading − mean (mN)",
          ylabel="Count")
for a in ax:
    a.grid(color=GRID, lw=0.8)
    a.spines[["top", "right"]].set_visible(False)
fig.tight_layout()
fig.savefig(D / "plots/earlier_calibration.png", dpi=120)
