#!/usr/bin/env python3
"""
Collect IMU (BNO055) data at known orientations and accelerations, for a
calibration certificate. No ROS: this script owns the robot and the serial
port, so stop arduino_bridge and waypoints first.

The Arduino must run arduino/imu_calibration/imu_calibration.ino.

    ros2 run ur_app_demo imu_calibration --ip 127.0.0.1 --port /dev/ttyACM0
    python3 imu_calibration.py --ip <robot ip> --port /dev/ttyACM0 --out run1.csv

1. Static: moves the wrist through ORIENTATIONS (joint angles), waits for the
   arm to settle, records HOLD_S seconds at each.
2. Dynamic: from HOME, straight-line moves along base axes with each
   acceleration in MOTIONS, there and back.

Everything is recorded continuously into one CSV, one row per IMU sample.
Each row has a `phase` label, the IMU data, and the robot state read at the
same moment (same PC clock):

    t_pc, phase, <IMU fields>, robot_t, tcp_pose[6], target_tcp_speed[6],
    actual_tcp_speed[6], tool_acc[3], up_tcp[3]

up_tcp is the reference: what an ideal accelerometer at rest reads in the
TCP frame, i.e. 9.81 m/s^2 pointing up (base z up, robot on the floor).
The IMU-to-TCP mount rotation is NOT assumed: it can be estimated from the
static phases afterwards, e.g. scipy Rotation.align_vectors(up_tcp, acc).

Robot acceleration reference for the dynamic phases: differentiate
target_tcp_speed over robot_t (base frame).
"""
import argparse
import csv
import math
import threading
import time

import numpy as np
import serial
from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface
from scipy.spatial.transform import Rotation

# ---------------------------------------------------------------------------
# EDIT HERE
# ---------------------------------------------------------------------------
# Start / end configuration: tool pointing straight down. Degrees.
HOME = [0, -90, 90, -90, -90, 0]

# Wrist-only changes from HOME, so the arm itself barely moves. The comment
# says which tool axis points up. Check the gripper's clearance for "+z up"
# (tool pointing up) before running.
ORIENTATIONS = [
    ("-z up (home)",  [0, -90, 90,  -90,  -90, 0]),
    ("-x up",         [0, -90, 90,  -90,    0, 0]),
    ("+z up",         [0, -90, 90,  -90,   90, 0]),
    ("+x up",         [0, -90, 90,  -90, -180, 0]),
    ("-y up",         [0, -90, 90, -180,  -90, 0]),
    ("+y up",         [0, -90, 90,    0,  -90, 0]),
    ("tilt -x-z",     [0, -90, 90,  -90,  -45, 0]),
    ("tilt -y-z",     [0, -90, 90, -135,  -90, 0]),
    ("tilt +y-z",     [0, -90, 90,  -45,  -90, 0]),
    ("tilt -x-y-z",   [0, -90, 90, -135,  -45, 0]),
    ("-z up, wrist3 90", [0, -90, 90, -90, -90, 90]),
]
SETTLE_S = 2.0     # wait after each move before recording
HOLD_S = 5.0       # record this long at each orientation

# (axis in base frame, distance m, speed m/s, acceleration m/s^2), from HOME,
# there and back. Distances are positive: up / along base x.
MOTIONS = [
    ("z", 0.15, 0.25, 0.25),
    ("z", 0.15, 0.25, 0.5),
    ("z", 0.15, 0.25, 1.0),
    ("x", 0.15, 0.25, 0.25),
    ("x", 0.15, 0.25, 0.5),
    ("x", 0.15, 0.25, 1.0),
]
REPEATS = 3        # each motion this many times

SPEED_J, ACC_J = 0.5, 0.5   # rad/s, rad/s^2 for the orientation moves
# ---------------------------------------------------------------------------

IMU_FIELDS = ["t_ms", "ax", "ay", "az", "gx", "gy", "gz", "lx", "ly", "lz",
              "cal_sys", "cal_gyro", "cal_acc", "cal_mag"]
G = 9.81
OK_SAFETY_MODES = (1, 2)    # NORMAL, REDUCED
MOVE_TIMEOUT_S = 60.0


def header():
    six = lambda p: [f"{p}_{a}" for a in ("x", "y", "z", "rx", "ry", "rz")]
    return (["t_pc", "phase"] + IMU_FIELDS + ["robot_t"] + six("tcp_pose")
            + six("target_tcp_speed") + six("actual_tcp_speed")
            + ["tool_acc_x", "tool_acc_y", "tool_acc_z",
               "up_tcp_x", "up_tcp_y", "up_tcp_z"])


class Recorder:
    """Reads the Arduino in a thread; every sample becomes a CSV row with
    the robot state and the current phase label."""

    def __init__(self, port, rr, path):
        self.ser = serial.Serial(port, 115200, timeout=0.5)
        self.rr = rr
        self.phase = "idle"
        self.rows = 0
        self.file = open(path, "w", newline="")
        self.csv = csv.writer(self.file)
        self.csv.writerow(header())
        self.running = True
        self.error = None
        self.thread = threading.Thread(target=self._run, daemon=True)

    def wait_ready(self, timeout=10.0):
        """The Uno resets when the port opens; wait for its '# ready'."""
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            line = self.ser.readline().decode(errors="replace").strip()
            if line.startswith("#"):
                print("arduino:", line)
                if line == "# ready":
                    self.thread.start()
                    return
        raise RuntimeError("no '# ready' from the Arduino "
                           "(is imu_calibration.ino flashed?)")

    def _run(self):
        try:
            while self.running:
                line = self.ser.readline().decode(errors="replace").strip()
                if not line or line.startswith("#"):
                    if line:
                        print("arduino:", line)
                    continue
                values = line.split(",")
                if len(values) != len(IMU_FIELDS):
                    print("bad line:", line)
                    continue
                self._write(values)
        except Exception as exc:  # surfaced in the main thread
            self.error = exc

    def _write(self, imu):
        rr = self.rr
        pose = rr.getActualTCPPose()
        up_tcp = Rotation.from_rotvec(pose[3:]).inv().apply([0, 0, G])
        self.csv.writerow(
            [f"{time.monotonic():.4f}", self.phase] + imu
            + [rr.getTimestamp()] + list(pose)
            + list(rr.getTargetTCPSpeed()) + list(rr.getActualTCPSpeed())
            + list(rr.getActualToolAccelerometer()) + list(up_tcp))
        self.rows += 1

    def close(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=2.0)
        self.file.close()
        self.ser.close()


def wait_move(rc, rr, rec):
    """Wait for an asynchronous move; raise if the robot stops or faults."""
    t_end = time.monotonic() + MOVE_TIMEOUT_S
    time.sleep(0.1)
    while rc.getAsyncOperationProgressEx().isAsyncOperationRunning():
        if rr.getSafetyMode() not in OK_SAFETY_MODES:
            raise RuntimeError(f"robot stopped (safety mode {rr.getSafetyMode()})")
        if rec.error:
            raise RuntimeError(f"serial: {rec.error}")
        if time.monotonic() > t_end:
            raise RuntimeError("move timed out")
        time.sleep(0.02)


def move_j(rc, rr, rec, q_deg, phase):
    rec.phase = phase
    if not rc.moveJ([math.radians(a) for a in q_deg], SPEED_J, ACC_J, True):
        raise RuntimeError(f"moveJ rejected ({phase})")
    wait_move(rc, rr, rec)


def move_l(rc, rr, rec, pose, speed, acc, phase):
    rec.phase = phase
    if not rc.moveL(pose, speed, acc, True):
        raise RuntimeError(f"moveL rejected ({phase})")
    wait_move(rc, rr, rec)


def hold(rec, phase, seconds):
    rec.phase = phase
    time.sleep(seconds)


def check_reachable(rc):
    for name, q in [("HOME", HOME)] + ORIENTATIONS:
        if not rc.isJointsWithinSafetyLimits([math.radians(a) for a in q]):
            raise RuntimeError(f"{name} is outside the safety limits")
    start = rc.getForwardKinematics([math.radians(a) for a in HOME])
    for axis, dist, _, _ in MOTIONS:
        target = list(start)
        target["xyz".index(axis)] += dist
        if not rc.isPoseWithinSafetyLimits(target):
            raise RuntimeError(f"motion along {axis} by {dist} m leaves the "
                               "safety limits")


def summary(path):
    """Mean accelerometer reading per static orientation vs the reference."""
    data = np.genfromtxt(path, delimiter=",", names=True, dtype=None,
                         encoding=None)
    print(f"\n{'orientation':24s} {'|acc| m/s^2':>12s}  acc (IMU frame)"
          f"{'':12s}up_tcp (reference)")
    for name, _ in ORIENTATIONS:
        rows = data[data["phase"] == f"static:{name}"]
        if len(rows) == 0:
            continue
        acc = np.array([rows["ax"], rows["ay"], rows["az"]]).mean(axis=1)
        up = np.array([rows["up_tcp_x"], rows["up_tcp_y"],
                       rows["up_tcp_z"]]).mean(axis=1)
        print(f"{name:24s} {np.linalg.norm(acc):12.3f}  "
              f"{np.round(acc, 2)!s:26s}{np.round(up, 2)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--ip", default="192.168.1.254", help="robot or URSim")
    ap.add_argument("--port", default="/dev/ttyACM0", help="Arduino serial port")
    ap.add_argument("--out", default=time.strftime("imu_calibration_%Y%m%d_%H%M%S.csv"))
    args = ap.parse_args()

    rc = RTDEControlInterface(args.ip)
    rr = RTDEReceiveInterface(args.ip)
    rec = Recorder(args.port, rr, args.out)
    try:
        check_reachable(rc)
        rec.wait_ready()
        input("Gripper empty, path clear, e-stop in reach. Enter to start... ")

        move_j(rc, rr, rec, HOME, "move:home")
        for name, q in ORIENTATIONS:
            print("orientation:", name)
            move_j(rc, rr, rec, q, f"move:{name}")
            hold(rec, f"settle:{name}", SETTLE_S)
            hold(rec, f"static:{name}", HOLD_S)

        move_j(rc, rr, rec, HOME, "move:home")
        start = rr.getActualTCPPose()
        for axis, dist, speed, acc in MOTIONS:
            target = list(start)
            target["xyz".index(axis)] += dist
            for i in range(REPEATS):
                label = f"dyn:{axis}:a{acc}:v{speed}:{i}"
                print("motion:", label)
                hold(rec, f"settle:{label}", SETTLE_S)
                move_l(rc, rr, rec, target, speed, acc, label + ":out")
                hold(rec, f"settle:{label}", SETTLE_S)
                move_l(rc, rr, rec, start, speed, acc, label + ":back")
        hold(rec, "done", SETTLE_S)
        print(f"done: {rec.rows} samples in {args.out}")
    except KeyboardInterrupt:
        print("interrupted")
    except RuntimeError as exc:
        print(f"stopped: {exc}")
    finally:
        for stop, decel in ((rc.stopL, 2.0), (rc.stopJ, 2.0)):
            try:
                stop(decel)
            except Exception:
                pass
        rec.close()
        try:
            rc.stopScript()
        except Exception:
            pass
    if rec.rows:
        summary(args.out)


if __name__ == "__main__":
    main()
