#!/usr/bin/env python3
"""C2: move the tool 10 cm along its own x, y, z (and back) while recording.

    python3 docs/C2_imu_calibration/run.py [AXES] [--dist 0.10 --speed 0.25 --acc 1.0] [--out DIR]

AXES: any of x y z (default xyz), tool frame, out along DIRECTION, then back.
The orientation never changes (pure translation), so every point of the tool,
the IMU included, feels the same acceleration as the TCP.

Before: set a start pose by hand / pendant with >= dist free space along tool
+x, +y, -z (tool pointing down: -z = up, away from the table). Keep a hand on the e-stop: there is no force stop in this script.
Needs arduino_bridge running (with /arduino_accel). Records with
tools/record_run.py into data/<time>_<AXES>/; then run calibrate.py.
"""
import argparse
import signal
import subprocess
import sys
import time
from pathlib import Path

from rtde_control import RTDEControlInterface

D = Path(__file__).parent
ROOT = D.parents[1]
TOPICS = ["/arduino_accel", "/arduino_force_raw", "/arduino_force"]
REST_S = 1.0     # still before / between moves (gives the rest reading)
DIRECTION = {"x": +1, "y": +1, "z": -1}   # z: away from the table (tool points down)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("axes", nargs="?", default="xyz")
    p.add_argument("--dist", type=float, default=0.10, help="m (default 0.10)")
    p.add_argument("--speed", type=float, default=0.25, help="m/s (default 0.25)")
    p.add_argument("--acc", type=float, default=1.0, help="m/s^2 (default 1.0)")
    p.add_argument("--ip", default="192.168.1.254")
    p.add_argument("--out", default=str(D / "data"), help="run folders go here (S1 uses its own)")
    args = p.parse_args()
    if not set(args.axes) <= set("xyz"):
        sys.exit("AXES: letters from xyz")

    rc = RTDEControlInterface(args.ip)
    start = rc.getForwardKinematics()          # current TCP pose, base frame
    print("start pose", [round(v, 4) for v in start])
    print(f"moves: {args.dist * 100:.0f} cm along tool "
          f"{', '.join(('+' if DIRECTION[a] > 0 else '-') + a for a in args.axes)} and back, "
          f"{args.speed} m/s, {args.acc} m/s^2")
    if input("space clear, hand on e-stop? [y/N] ").strip().lower() != "y":
        rc.disconnect()
        return

    rec = subprocess.Popen(
        [sys.executable, "-u", str(ROOT / "tools/record_run.py"), args.axes, "-d", "120",
         "--out", args.out, "--topics", *TOPICS,
         "--note", f"tool-frame moves {args.axes}, {args.dist} m, {args.speed} m/s, {args.acc} m/s^2"],
        stdout=subprocess.PIPE, text=True)
    for line in rec.stdout:                     # wait until it records
        print(line, end="")
        if line.startswith("recording"):
            break
    if rec.poll() is not None:
        rc.disconnect()
        sys.exit("record_run did not start (arduino_bridge running?)")
    try:
        time.sleep(REST_S)
        for ax in args.axes:
            off = [0.0] * 6
            off["xyz".index(ax)] = DIRECTION[ax] * args.dist
            for target in (rc.poseTrans(start, off), start):
                if not rc.moveL(target, args.speed, args.acc):
                    raise RuntimeError(f"moveL failed ({ax}); RTDE drop? record again")
                time.sleep(REST_S)
    finally:
        rec.send_signal(signal.SIGINT)          # stop recording (not marked bad)
        print(rec.communicate()[0], end="")
        rc.stopScript()
        rc.disconnect()


if __name__ == "__main__":
    main()
