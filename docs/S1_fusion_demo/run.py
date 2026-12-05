#!/usr/bin/env python3
"""S1: go to the fixed start pose, then C2's tool-frame moves (x, y, z) while recording.

    python3 docs/S1_fusion_demo/run.py [AXES] [C2 run.py options, e.g. --speed 0.25]

AXES default xyz: 10 cm along tool +x (= gauge axis) and back, then tool +y, then tool -z (up).
Speed: set the pendant slider (40 % first, then 100 %).
Needs arduino_bridge running. Runs go to data/; then analyze.py.
Keep a hand on the e-stop: no force stop in these moves.
"""
import os
import sys
from pathlib import Path

from rtde_control import RTDEControlInterface

D = Path(__file__).parent
ROOT = D.parents[1]
IP = "192.168.1.254"
# Joint angles (rad) of the start pose, read 2026-12-05 (= C2's start pose):
# base_link -0.218, 0.244, 0.170 m, tool pointing down; >= 10 cm free along tool +x, +y, -z (up).
START_Q = [1.8852, -1.5515, 1.3535, -1.3733, -1.5654, 0.3177]


def main():
    args = sys.argv[1:]
    if not args or args[0].startswith("-"):
        args = ["xyz"] + args
    rc = RTDEControlInterface(IP)
    if input("move to the S1 start pose (moveJ)? [y/N] ").strip().lower() != "y":
        rc.disconnect()
        return
    ok = rc.moveJ(START_Q, 0.5, 0.5)
    rc.stopScript()
    rc.disconnect()
    if not ok:
        sys.exit("moveJ failed (RTDE drop?); run again")
    os.execv(sys.executable, [sys.executable, str(ROOT / "docs/C2_imu_calibration/run.py"),
                              *args, "--out", str(D / "data")])


if __name__ == "__main__":
    main()
