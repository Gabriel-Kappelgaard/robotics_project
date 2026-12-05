#!/usr/bin/env python3
"""C5: record the HC-SR04 for 3 s at each point; move the robot by hand in between.

    python3 docs/C5_distance_sensor/measure.py [-d 3] [--ip 192.168.1.254]

Loop: move the robot (pendant / freedrive) so the sensor faces the flat target,
keep still, type the true distance (sensor front face -> target, mm, by ruler)
and Enter -> records /arduino_distance_raw (echo time, us) for 3 s. q = quit.
arduino_bridge must run. Each point is saved as data/<time>_<TRUE_MM>mm.csv
(t, echo_us) and appended to data/points.csv with the robot TCP y (m, RTDE;
blank if the robot can't be reached), so robot y can serve as a cross-check.
Fit all points afterwards: analyze.py.
"""
import argparse
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

D = Path(__file__).parent
sys.path.insert(0, str(D.parents[1] / "tools"))
from force_at_rest import TopicRecorder, record  # noqa: E402

TOPIC = "/arduino_distance_raw"
NOMINAL_MM_PER_US = 0.1715   # 343 m/s, there and back
RATE_HZ = 20                 # firmware DIST_PERIOD_MS = 50


def robot_y(rtde):
    try:
        return rtde.getActualTCPPose()[1] if rtde else None
    except Exception:
        return None


def main():
    p = argparse.ArgumentParser()
    p.add_argument("-d", "--duration", type=float, default=3.0, help="seconds per point (default 3)")
    p.add_argument("--ip", default="192.168.1.254")
    args = p.parse_args()

    try:
        from rtde_receive import RTDEReceiveInterface
        rtde = RTDEReceiveInterface(args.ip)
    except Exception as e:
        print(f"robot not reachable ({e}): robot y left blank")
        rtde = None
    rec = TopicRecorder([TOPIC])
    (D / "data").mkdir(exist_ok=True)
    points = D / "data" / "points.csv"
    if not points.exists():
        points.write_text("file,true_mm,robot_y_m,n,echo_us_mean,echo_us_std\n")

    while True:
        s = input("\ntrue distance in mm (q = quit): ").strip()
        if s.lower() == "q":
            break
        try:
            true_mm = float(s)
        except ValueError:
            print("a number, please")
            continue
        y = robot_y(rtde)
        t, us = record(rec, args.duration)[TOPIC]
        if len(us) < 2:
            print("no echoes (target out of range / bridge not running?) -> not saved")
            continue
        name = f"{datetime.now():%Y%m%d-%H%M%S}_{true_mm:g}mm"
        np.savetxt(D / "data" / f"{name}.csv", np.column_stack([t, us]), delimiter=",",
                   fmt="%.4f", header="t,echo_us", comments="")
        with points.open("a") as f:
            f.write(f"{name}.csv,{true_mm:g},{'' if y is None else f'{y:.5f}'},"
                    f"{len(us)},{us.mean():.2f},{us.std(ddof=1):.2f}\n")
        mm = NOMINAL_MM_PER_US * us
        print(f"{name}: n {len(us)} ({100 * (1 - len(us) / (RATE_HZ * args.duration)):.0f} % missing), "
              f"robot y {'-' if y is None else f'{1000 * y:.1f} mm'}")
        print(f"  echo {us.mean():.1f} us, σ {us.std(ddof=1):.1f} us -> nominal {mm.mean():.1f} mm, "
              f"σ {mm.std(ddof=1):.2f} mm, error {mm.mean() - true_mm:+.1f} mm")
        print("move the robot to the next point")
    rec.stop()


if __name__ == "__main__":
    main()
