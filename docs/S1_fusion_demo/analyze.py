#!/usr/bin/env python3
"""S1: raw vs corrected force during the tool x move (gauge axis) and the y, z moves.

    python3 docs/S1_fusion_demo/analyze.py [run dirs ...]   (default: all ok runs in data/)

Per run: plots/<run>.png, one column per move (x, y, z). Rows: force raw / corrected,
acceleration (IMU a_y, filtered as in the bridge, robot along tool x),
tool speed. Prints per move (grey band in the plot), motion part only (value - value at rest before the move):
    rms raw, rms corrected, peak |raw - corrected|
Pass: x move: rms corrected <= 0.5 * rms raw;  y, z moves: peak |raw - corrected| < 0.25 * peak |raw| on x.
"""
import argparse
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.signal import butter, sosfilt, sosfilt_zi  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

D = Path(__file__).parent
sys.path.insert(0, str(D.parents[1] / "tools"))
from plot_run import BASE_LINK, load_run  # noqa: E402

LOWPASS_HZ, DELAY_S = 2.0, 0.04   # bridge's a_y filter (arduino_bridge lowpass_hz, delay_s)
MOVING = 0.05       # m/s: tool speed above this = moving (0.01 caught glitches at 100 %)
PAD_S = (1.0, 1.5)  # s shown before / after a move
REST_S = (0.7, 0.3) # rest reference: this long before the move start (the previous move's tail is gone by then)
EVAL_S = (0.3, 0.8) # evaluated from this before the move start to this after its end (gauge lag + 0.17 s average delay)
PASS_X = 0.5        # rms corrected / rms raw on the x move
PASS_YZ = 0.25      # peak |raw - corrected| on y, z < this * peak |raw| on x (user: scales with speed)


def tool_speed(robot):
    """TCP linear speed in the tool frame (N x 3)."""
    v_base = robot["speed"][:, :3] * BASE_LINK          # back to the UR base frame
    R = Rotation.from_rotvec(robot["pose"][:, 3:6])
    return R.inv().apply(v_base)


def analyze(run_dir):
    run = load_run(run_dir)
    robot, tp = run["robot"], run["topics"]
    keep = np.unique(robot["t"], return_index=True)[1]     # drop repeated timestamps
    robot = {k: robot[k][keep] for k in ("t", "speed", "pose")}
    t_r, v = robot["t"], tool_speed(robot)
    a_rob = np.gradient(v[:, 0], t_r)
    a_rob = np.convolve(a_rob, np.ones(20) / 20, mode="same")     # 40 ms, for the plot only
    acc, raw, cor = tp["arduino_accel"], tp["arduino_force_raw"], tp["arduino_force"]
    sos = butter(2, LOWPASS_HZ, fs=100, output="sos")
    ay_f = sosfilt(sos, acc["y"], zi=sosfilt_zi(sos) * acc["y"][0])[0]

    fig, axs = plt.subplots(3, 3, figsize=(17, 8), sharex="col", sharey="row")
    rows, x_peak = [], np.nan
    for col, ax_i in enumerate((0, 1, 2)):
        moving = np.abs(v[:, ax_i]) > MOVING
        if not moving.any():
            continue
        m0, m1 = t_r[moving][0], t_r[moving][-1]
        t0, t1 = m0 - PAD_S[0], m1 + PAD_S[1]
        rest = (raw["t"] > m0 - REST_S[0]) & (raw["t"] < m0 - REST_S[1])
        win = (raw["t"] > m0 - EVAL_S[0]) & (raw["t"] < m1 + EVAL_S[1])
        r_dyn = raw["data"] - np.median(raw["data"][rest])
        c_dyn = cor["data"] - np.median(cor["data"][rest])
        rms_r, rms_c = np.sqrt(np.mean(r_dyn[win] ** 2)), np.sqrt(np.mean(c_dyn[win] ** 2))
        peak_d = np.max(np.abs(r_dyn[win] - c_dyn[win]))
        name = "xyz"[ax_i]
        if name == "x":
            x_peak = np.max(np.abs(r_dyn[win]))
            ok = rms_c <= PASS_X * rms_r
        else:
            ok = peak_d < PASS_YZ * x_peak   # no x move in the run -> FAIL
        rows.append((name, rms_r, rms_c, peak_d, ok))

        a = axs[0, col]
        a.plot(raw["t"], raw["data"], ".-", label="raw")
        a.plot(cor["t"], cor["data"], ".-", label="corrected (bridge)")
        a.set(title=f"move along tool {name}: {'PASS' if ok else 'FAIL'}\nrms raw {1000 * rms_r:.0f} mN, "
                    f"corrected {1000 * rms_c:.0f} mN, peak |raw−corr| {1000 * peak_d:.0f} mN", ylabel="force (N)")
        a = axs[1, col]
        a.plot(acc["t"], acc["y"], color="0.75", lw=0.8, label="IMU a_y")
        a.plot(acc["t"] + DELAY_S, ay_f, label=f"IMU a_y, {LOWPASS_HZ:g} Hz + {1000 * DELAY_S:.0f} ms (bridge)")
        a.plot(t_r, a_rob, "k", lw=1, label="robot, tool x")
        a.set(ylabel="accel (m/s²)")
        a = axs[2, col]
        a.plot(t_r, v[:, 0], label="tool x")
        a.plot(t_r, v[:, 1], label="tool y")
        a.plot(t_r, v[:, 2], label="tool z")
        a.set(ylabel="speed (m/s)", xlabel="time (s, robot clock)", xlim=(t0, t1))
        for a in axs[:, col]:
            a.axvspan(m0 - EVAL_S[0], m1 + EVAL_S[1], color="0.9", zorder=0)
    for a in axs[:, 0]:
        a.legend(loc="upper right", fontsize=8)
    for a in axs.flat:
        a.grid(alpha=0.3)
    fig.suptitle(f"S1 {Path(run_dir).name}  (gauge axis = tool x)")
    fig.tight_layout()
    out = D / "plots" / f"{Path(run_dir).name}.png"
    out.parent.mkdir(exist_ok=True)
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return rows, out


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("runs", nargs="*")
    args = p.parse_args()
    runs = args.runs or sorted(r for r in (D / "data").iterdir() if r.is_dir())
    for r in runs:
        if not args.runs and not load_run(r)["meta"].get("ok"):
            print(f"{Path(r).name}: not ok, skipped")
            continue
        rows, out = analyze(r)
        print(f"\n{Path(r).name} -> {out.relative_to(D)}")
        print("move  rms raw (mN)  rms corr (mN)  peak |raw-corr| (mN)  pass")
        for name, rr, rc, pk, ok in rows:
            print(f"  {name}   {1000 * rr:10.1f}  {1000 * rc:12.1f}  {1000 * pk:18.1f}    {'PASS' if ok else 'FAIL'}")


if __name__ == "__main__":
    main()
