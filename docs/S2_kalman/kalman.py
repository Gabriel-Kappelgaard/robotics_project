#!/usr/bin/env python3
"""
S2 proof of concept: 1-D Kalman filter on the distance sensor, with the robot's
y motion as the prediction input. Runs offline on a Y1 csv log (waypoints.py).

    python3 docs/S2_kalman/kalman.py <log.csv> [--q-mm 0.1] [--r-mm 2.0]

State d = gripper-to-face distance (m).
  predict: d = d + (y_k - y_{k-1})      robot motion, u = dy, Q = q^2
  update:  z = /arduino_distance        R = r^2 (C5 noise sigma ~2 mm)
Plot: sensor, robot y (shifted onto the sensor), Kalman estimate vs time.
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from filterpy.kalman import KalmanFilter  # noqa: E402

# Column names in the Y1 csv (change here if Y1 names them differently)
COL_T, COL_Y, COL_D = "t", "y", "distance"


def load(path):
    """csv with header -> t, y, d arrays (rows without a distance dropped)."""
    data = np.genfromtxt(path, delimiter=",", names=True)
    t, y, d = data[COL_T], data[COL_Y], data[COL_D]
    ok = np.isfinite(d) & (d > 0)
    return t[ok], y[ok], d[ok]


def run_filter(y, d, q, r):
    """Kalman estimate at every row; sensor update only when a new value arrives."""
    kf = KalmanFilter(dim_x=1, dim_z=1)
    kf.x[:] = d[0]
    kf.F[:] = 1.0
    kf.B = np.array([[1.0]])
    kf.H[:] = 1.0
    kf.Q[:] = q ** 2
    kf.R[:] = r ** 2
    kf.P[:] = r ** 2
    est = np.empty_like(d)
    est[0] = d[0]
    for k in range(1, len(d)):
        kf.predict(u=y[k] - y[k - 1])
        if d[k] != d[k - 1]:            # 20 Hz sensor, log may repeat the last value
            kf.update(d[k])
        est[k] = kf.x[0, 0]
    return est


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("csv")
    p.add_argument("--q-mm", type=float, default=0.1, help="process noise sigma per step (mm)")
    p.add_argument("--r-mm", type=float, default=2.0, help="sensor noise sigma (mm, C5)")
    a = p.parse_args()

    t, y, d = load(a.csv)
    est = run_filter(y, d, a.q_mm / 1000, a.r_mm / 1000)
    off = np.median(d - y)               # robot y has no absolute zero: shift it onto the sensor
    ref = y + off
    s_sensor = 1000 * np.std(d - ref)
    s_kf = 1000 * np.std(est - ref)
    print(f"std vs robot y: sensor {s_sensor:.2f} mm, Kalman {s_kf:.2f} mm")
    print(f"end: sensor {1000 * d[-1]:.1f} mm, Kalman {1000 * est[-1]:.1f} mm, "
          f"robot y {1000 * y[-1]:.1f} mm")

    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t - t[0], 1000 * d, ".", ms=3, color="0.6", label=f"sensor (std {s_sensor:.1f} mm)")
    ax.plot(t - t[0], 1000 * ref, lw=1, label="robot y (shifted)")
    ax.plot(t - t[0], 1000 * est, lw=1.5, label=f"Kalman (std {s_kf:.1f} mm)")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("distance to face (mm)")
    ax.set_title(f"{Path(a.csv).name}   Q = ({a.q_mm} mm)², R = ({a.r_mm} mm)²", fontsize=9)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    out = Path(__file__).parent / "plots" / (Path(a.csv).stem + "_kalman.png")
    out.parent.mkdir(exist_ok=True)
    fig.savefig(out, dpi=120)
    print(out)


if __name__ == "__main__":
    main()
