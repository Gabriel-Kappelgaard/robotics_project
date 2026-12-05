#!/usr/bin/env python3
"""C2: fit how the IMU is mounted from the robot's known tool-frame moves.

    python3 docs/C2_imu_calibration/calibrate.py [RUN_DIR ...] [--lowpass 3]   (default: all ok runs in data/)
    --lowpass 0: no filter (plots get suffix _unfiltered), shows the vibration

Math (README, Method):
  low-pass both (3 Hz, 2nd-order Butterworth, zero phase): removes gripper vibration (~±1.5 m/s²)
  robot acceleration in the TCP frame:  a = R_base_tcp^T · d(v_TCP)/dt
  IMU motion part:                      r_dyn = r - r_rest      (gravity + bias cancel: pure translation)
  model:                                r_dyn(t) = M · a(t - tau)        M: 3x3, tau: IMU lag
  fit:                                  M by linear least squares, tau by grid search
  split:                                M = P · U  (polar):  U = mounting rotation (rows = IMU axes in TCP frame),
                                        P = scale / cross-axis
  calibrated:                           a_hat = M^-1 · r_dyn
  gauge:                                raw_dyn = k · a   ->  gauge axis k/|k|, |k| ~ mass below the gauge
Prints the values, saves plots/calibration.png and plots/timeseries_<run>.png.
"""
import argparse
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.linalg import polar  # noqa: E402
from scipy.signal import butter, filtfilt  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

D = Path(__file__).parent
sys.path.insert(0, str(D.parents[1] / "tools"))
from plot_run import read_csv, vector  # noqa: E402

LOWPASS_HZ = 3.0       # same filter on robot and IMU (zero phase: adds no lag). 2-3 Hz agree
REST_V = 0.001         # m/s: robot at rest below this
TAUS = np.arange(-0.10, 0.30, 0.005)   # s, lag grid (sensor after robot = positive)
M_FW = 0.336           # kg, GRIPPER_MASS in the sketch (C3)
AX = "xyz"


def lowpass(y, fs):
    """Zero-phase 2nd-order Butterworth low-pass along axis 0."""
    if not LOWPASS_HZ:
        return y
    b, a = butter(2, LOWPASS_HZ / (fs / 2))
    return filtfilt(b, a, y, axis=0)


def load(run):
    """Run folder -> dict of robot accel (TCP frame) and topic samples, all on robot time."""
    rob = read_csv(run / "robot.csv")
    t = rob["timestamp"]
    keep = np.r_[True, np.diff(t) > 0]                         # drop duplicate packets
    t, v, pose = t[keep], vector(rob, "actual_TCP_speed")[keep, :3], vector(rob, "actual_TCP_pose")[keep]
    a_base = lowpass(np.gradient(v, t, axis=0), 500)
    R = Rotation.from_rotvec(pose[0, 3:])                      # base <- TCP, constant (translation only)
    acc = read_csv(run / "arduino_accel.csv")
    fr = read_csv(run / "arduino_force_raw.csv")
    fc = read_csv(run / "arduino_force.csv")
    return {"name": run.name, "t": t, "a": R.inv().apply(a_base), "speed": np.linalg.norm(v, axis=1),
            "t_imu": acc["robot_t"], "imu": lowpass(np.column_stack([acc["x"], acc["y"], acc["z"]]), 100),
            "t_f": fr["robot_t"], "raw": fr["data"], "t_fc": fc["robot_t"], "cor": fc["data"]}


def at(run, t):
    """Robot accel (TCP frame) and 'at rest' flag at times t."""
    a = np.column_stack([np.interp(t, run["t"], run["a"][:, i]) for i in range(3)])
    rest = np.interp(t, run["t"], run["speed"]) < REST_V
    inside = (t > run["t"][0] + 0.1) & (t < run["t"][-1] - 0.1)
    return a, rest, inside


def dyn(run, t, y, tau):
    """Rest-subtracted sensor samples and the robot accel tau earlier."""
    a, rest, inside = at(run, t - tau)
    return a[inside], (y - np.median(y[rest & inside], axis=0))[inside], (y[rest & inside])


def fit(runs, tau, key="imu", t_key="t_imu"):
    A, Y = [], []
    for r in runs:
        a, y, _ = dyn(r, r[t_key], r[key], tau)
        A.append(a)
        Y.append(y)
    A, Y = np.vstack(A), np.concatenate(Y) if Y[0].ndim == 1 else np.vstack(Y)
    X, *_ = np.linalg.lstsq(A, Y, rcond=None)                  # Y = A @ X
    res = Y - A @ X
    cov = np.linalg.inv(A.T @ A)                               # parameter covariance / sigma^2
    return X.T, res, A, Y, cov


def best_tau(runs, key, t_key):
    rms = [np.sqrt(np.mean(fit(runs, tau, key, t_key)[1] ** 2)) for tau in TAUS]
    return TAUS[int(np.argmin(rms))], np.array(rms)


def axis_name(u):
    """Unit vector -> nearest signed TCP axis and the angle to it (deg)."""
    j = int(np.argmax(np.abs(u)))
    return f"{'+' if u[j] > 0 else '-'}{AX[j]}", np.degrees(np.arccos(min(1.0, abs(u[j]))))


def main():
    global LOWPASS_HZ
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*")
    ap.add_argument("--lowpass", type=float, default=LOWPASS_HZ, help="Hz, 0 = off")
    args = ap.parse_args()
    LOWPASS_HZ = args.lowpass
    tag = "" if LOWPASS_HZ else "_unfiltered"
    print(f"low-pass {LOWPASS_HZ:g} Hz" if LOWPASS_HZ else "no low-pass")
    dirs = [Path(p) for p in args.runs] or sorted(p for p in (D / "data").iterdir() if p.is_dir())
    dirs = [p for p in dirs if json.loads((p / "meta.json").read_text())["ok"]]
    if not dirs:
        sys.exit("no ok runs in data/")
    runs = [load(p) for p in dirs]
    print(f"{len(runs)} runs: {', '.join(r['name'] for r in runs)}")

    # IMU: lag, M, mounting rotation U, scale P
    tau, rms_tau = best_tau(runs, "imu", "t_imu")
    M, res, A, Y, cov = fit(runs, tau)
    P, U = polar(M, side="left")[::-1]                         # M = P @ U
    sig = res.std(axis=0, ddof=12)
    sig_M = sig[:, None] * np.sqrt(np.diag(cov))[None, :]      # sigma of each M entry
    noise = np.std(np.vstack([dyn(r, r["t_imu"], r["imu"], tau)[2] for r in runs]), axis=0, ddof=1)
    print(f"\nIMU lag tau = {1000 * tau:.0f} ms;  samples {len(A)}")
    print("M (IMU = M · TCP accel):\n", np.array2string(M, precision=3, suppress_small=True))
    print("sigma(M):\n", np.array2string(sig_M, precision=3))
    print(f"det U = {np.linalg.det(U):+.3f} (+1 = rotation; -1 = an axis is flipped)")
    for i in range(3):
        name, ang = axis_name(U[i])
        print(f"IMU +{AX[i]} = TCP {name}, {ang:.2f} deg off;  scale P_{AX[i]}{AX[i]} = {P[i, i]:.3f}")
    print(f"IMU noise at rest σ (x, y, z) = {np.array2string(noise, precision=3)} m/s^2")

    # Repeatability: same fit per run (same tau)
    per = []
    for r in runs:
        Mi = fit([r], tau)[0]
        Ui = polar(Mi, side="left")[0]
        per.append([axis_name(Ui[i])[1] for i in range(3)])
    per = np.array(per)
    if len(runs) > 1:
        print("angle off per run (deg), std over runs:",
              np.array2string(per.std(axis=0, ddof=1), precision=2))

    # Accuracy: residual per TCP axis, before (assume IMU axes = TCP axes) / after (M^-1)
    a_hat = np.linalg.solve(M, Y.T).T
    before = np.sqrt(np.mean((Y - A) ** 2, axis=0))
    after = np.sqrt(np.mean((a_hat - A) ** 2, axis=0))
    print(f"residual RMS per TCP axis before {np.array2string(before, precision=3)}, "
          f"after {np.array2string(after, precision=3)} m/s^2")

    # Gauge: raw_dyn = k · a
    tau_f, _ = best_tau(runs, "raw", "t_f")
    k = fit(runs, tau_f, "raw", "t_f")[0]
    u_g = k / np.linalg.norm(k)
    g_imu = U @ u_g                                            # gauge axis in IMU frame
    _, mis = axis_name(g_imu)
    sign = np.sign(g_imu[1])
    print(f"\ngauge lag {1000 * tau_f:.0f} ms;  k = {np.array2string(k, precision=3)} N/(m/s^2), "
          f"|k| = {np.linalg.norm(k):.3f} kg (C3: {M_FW})")
    print(f"gauge axis = IMU {axis_name(g_imu)[0]}, {mis:.2f} deg off")
    print(f"raw ≈ {'+' if sign > 0 else '-'}|k|·a_y  ->  correction should be "
          f"corrected = raw {'-' if sign > 0 else '+'} m·a_y   (sketch now: raw - m·a_y)")
    for r in runs:
        _, yr, _ = dyn(r, r["t_f"], r["raw"], tau_f)
        _, yc, _ = dyn(r, r["t_fc"], r["cor"], tau_f)
        print(f"  {r['name']}: motion part RMS raw {yr.std():.3f} N, corrected (sketch) {yc.std():.3f} N")

    # Plots
    fig, axs = plt.subplots(1, 3, figsize=(13, 3.8))
    x = np.arange(3)
    axs[0].bar(x - 0.2, before, 0.4, label="before (IMU axes = TCP axes)")
    axs[0].bar(x + 0.2, after, 0.4, label="after (M⁻¹)")
    axs[0].axhline(0.05, color="k", ls=":", lw=1, label="0.05 m/s²")
    axs[0].set(xticks=x, xticklabels=[f"TCP {a}" for a in AX], ylabel="residual RMS (m/s²)",
               title="IMU vs robot acceleration")
    axs[0].legend(fontsize=7)
    for i in range(3):
        axs[1].hist(a_hat[:, i] - A[:, i], bins=60, histtype="step", label=f"TCP {AX[i]}")
    axs[1].set(xlabel="after: IMU − robot (m/s²)", ylabel="samples", title="residuals")
    axs[1].legend(fontsize=7)
    axs[2].plot(1000 * TAUS, rms_tau)
    axs[2].axvline(1000 * tau, color="k", ls=":")
    axs[2].set(xlabel="lag τ (ms)", ylabel="residual RMS (m/s²)", title=f"IMU lag: {1000 * tau:.0f} ms")
    fig.tight_layout()
    fig.savefig(D / "plots" / f"calibration{tag}.png", dpi=120)

    for r in runs:
        a, y, _ = dyn(r, r["t_imu"], r["imu"], tau)
        t = r["t_imu"][at(r, r["t_imu"] - tau)[2]] - r["t"][0]
        yh = np.linalg.solve(M, y.T).T
        fig, axs = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
        for i in range(3):
            axs[i].plot(t, a[:, i], "k", lw=1.5, label="robot")
            axs[i].plot(t, y[:, i], lw=0.8, label="IMU before")
            axs[i].plot(t, yh[:, i], lw=0.8, label="IMU after")
            axs[i].set(ylabel=f"TCP {AX[i]} (m/s²)")
        axs[0].legend(fontsize=7, ncol=3)
        a_f, yr, _ = dyn(r, r["t_f"], r["raw"], tau_f)
        tf = r["t_f"][at(r, r["t_f"] - tau_f)[2]] - r["t"][0]
        _, yc, _ = dyn(r, r["t_fc"], r["cor"], tau_f)
        tc = r["t_fc"][at(r, r["t_fc"] - tau_f)[2]] - r["t"][0]
        axs[3].plot(tf, yr, ".-", lw=0.8, label="raw")
        axs[3].plot(tc, yc, ".-", lw=0.8, label="corrected (sketch)")
        axs[3].plot(tf, a_f @ k, "k", lw=1, label="k · a (fit)")
        axs[3].set(ylabel="force − rest (N)", xlabel="robot time (s)")
        axs[3].legend(fontsize=7, ncol=3)
        axs[0].set_title(f"{r['name']}: motion part, IMU lag {1000 * tau:.0f} ms")
        fig.tight_layout()
        fig.savefig(D / "plots" / f"timeseries_{r['name']}{tag}.png", dpi=110)
        plt.close(fig)
    print(f"\nplots: {D / 'plots'}")


if __name__ == "__main__":
    main()
