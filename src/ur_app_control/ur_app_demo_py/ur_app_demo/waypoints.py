#!/usr/bin/env python3
"""
Move a UR robot through a list of steps (moves, gripper, pauses) using ur_rtde.

Runs every entry in WAYPOINTS, top to bottom. ~/robotics_project/main.py runs
its own list (the pick and place) through the same code with run(). Talks to the robot directly
over RTDE: no ur_robot_driver and no MoveIt are needed (and ur_robot_driver
must NOT be controlling the robot at the same time).

Force stop: the node listens on /arduino_force (std_msgs/Float32 in N, published by
arduino_bridge). The value is signed; when its size, in either direction,
reaches `threshold` the robot is stopped. Once it has stayed below `threshold - hysteresis` for `resume_delay` seconds, the
robot continues to the SAME waypoint.

Run:
    ros2 run ur_app_demo waypoints --ros-args \
        -p robot_ip:=<ip> -p threshold:=<N, e.g. 5.0>
    ros2 run ur_app_demo waypoints --ros-args \
        -p robot_ip:=<ip> -p force_stop:=false      # no force sensor

Each step has a "name" and ONE of:

    "pose":    [x, y, z, roll, pitch, yaw]   TCP in base_link (the ROS frame)
               x, y, z in metres, roll/pitch/yaw in degrees
               add "linear": True for a straight-line move (moveL),
               otherwise the robot moves linearly in joint space (moveJ_IK)
    "joints":  [base, shoulder, elbow, wrist1, wrist2, wrist3]
               all in degrees
    "gripper": "close" or "open". Publishes 1 / 0 on /gripper_cmd;
               arduino_bridge sends it to the Arduino, which moves the gripper
               and switches the mass compensation (1 = holding the rod).
    "pause":   seconds to wait

Gripper and pause steps don't wait for a low force; moves do.

Moves may add "speed" (rad/s for joint moves, m/s for linear moves) to
override the default speed for that step, and "force_stop": False to ignore
the force thresholds for that move only (a dead sensor still stops it).

Insert: a "pose" step with "insert": True pushes the tool straight along y
(base_link) with a speed command until it reaches the pose's y, keeping its
orientation; the pose's x and z are the nominal hole position. When the
force reaches `contact_threshold` (below `threshold`) it stops and slides to
the next x/z offset of a square spiral around the nominal position
(`search_step_mm` apart, up to +-`search_max_mm`), feeding `search_feed_mm`
further along y on the way so the rod stays pressed against the face, and
turning the last joint (wrist 3, about the tool z axis) to +`search_rot_deg`
and -`search_rot_deg` on alternate slides. After
`SETTLE_SECONDS`, if the force has dropped (clear of what it hit) it pushes
on, else it tries the next offset. No offset left: FAULT. "speed" sets the
push speed (m/s).
A contact at least `search_reset_mm` further along y than the one that started
the current search (it got further into the hole) starts a new search, centred
on the x/z it got there with.
During an insert, `threshold` doesn't back off or wait: it stops the push
or slide and goes straight on to the next offset, at the same y (no feed).
A slide without feed moves only sideways, so `threshold` doesn't stop it.
Inside the hole (zones with "search_step_mm") the feed goes by force: in
below `contact`, hold y between `contact` and `threshold`, back off
`search_feed_mm` at `threshold` (so the search doesn't press harder and harder).
An insert may add "zones": a list of {"until_y", "speed", "threshold",
"contact"} (m, m/s, N, N), in push order. While the TCP hasn't passed a
zone's until_y (base_link), that zone's push speed, stop threshold and
contact threshold apply; past the last until_y the last zone does. Without
zones: "speed" (or speed_l), `threshold` and `contact_threshold`.
A zone may add "search_step_mm" / "search_max_mm" (default: the settings) for
searches that start in it, e.g. finer steps once the rod is inside the hole.
The push ends at the pose's y (robot, precise) or, with `stop_distance` > 0,
as soon as /arduino_distance (HC-SR04 on the gripper, aimed along the push,
docs/C5_distance_sensor) reads `stop_distance` or less, whichever comes first.
A distance older than `stale_s` (no echo) is ignored; the y limit still holds.
Both values are logged at the end of the push.

Regrip end (docs/S4_regrip): an insert may add "empty_check": {"after_mm",
"below", "goal_y", "stop_distance"} (mm, N, m, m; stop_distance < 0 = off).
If the peak force over the push's first after_mm stays below `below`, the
gripper closed on nothing (behind the rod end): this push becomes the final
push, from behind, to goal_y / stop_distance, and every later step with
"unless_empty": True is skipped, until a gripper "close" step runs (next
rod, docs/Y3_multiple_rods).

Log (docs/Y1_full_cycle): with `log_dir` set, every control tick (20 ms) adds
a row of what the node already knows (robot time, TCP position/speed in
base_link, forces, distance, step, state, zone, search) and every log line an
event, all kept in memory and written once at the end (DONE, FAULT or Ctrl+C)
to <log_dir>/<YYYYmmdd-HHMMSS>_<log_label>/: ticks.csv, events.csv, meta.json.
To add a column, add it to _log_row().

The TCP is whatever is configured on the robot; with a zero TCP offset (the
URSim default) it is tool0.
"""

import csv
import json
import math
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface
from scipy.spatial.transform import Rotation
from std_msgs.msg import Float32, Int32


# ---------------------------------------------------------------------------
# EDIT HERE
# ---------------------------------------------------------------------------
WAYPOINTS = [
    {"name": "home",    "joints": [-58, -90, 108, -130, -90, 0]},
    #{"name": "above pick",     "pose": [-0.370, 0.170, 0.240, 180, 0, 0]},
    #{"name": "down to pick",   "pose": [-0.370, 0.170, 0.200, 180, 0, 0], "linear": True},
    #{"name": "home",    "joints": [355, -110, -70, -90, 90, 0]},
    #{"name": "point_D", "pose": [0.30, -0.10, 0.30, 180, 0, 0], "linear": False},
    #{"name": "point_E", "pose": [0.45,  0.00, 0.35, 180, 0, 0], "linear": False},
    # {"name": "home",    "joints": [0, -90, 90, -90, -90, 0]},
]
REPEAT = 1                    # run the whole list this many times (force stop test)

SPEED_J, ACC_J = 0.5, 0.5      # rad/s, rad/s^2   joint moves (moveJ, moveJ_IK)
SPEED_L, ACC_L = 0.10, 0.20    # m/s, m/s^2       linear moves (moveL)
DECEL_J, DECEL_L = 2.0, 2.0    # rad/s^2, m/s^2   used when the force stop hits
PAUSE_SECONDS = 0.5            # pause at each waypoint
GRIPPER_SECONDS = 1.0          # wait after a gripper step for it to open/close
SHIFT_SPEED, SHIFT_ACC = 0.01, 0.2    # m/s, m/s^2  sliding to a search offset
SETTLE_SECONDS = 0.2           # after sliding, before judging the force (Y2: 0.1 -> 0.2, >= 1 new HX711 sample after a 0.15 s slide)
# speedL's time argument. ur_rtde's speed thread on the robot calls
# speedl(..., t=SPEED_T) in a loop; with time 0 it calls speedl without t,
# the loop never yields and the controller stops with C271A1 (low level
# real-time thread). The thread keeps moving on its own until speedStop.
SPEED_T = 0.1
# ---------------------------------------------------------------------------

# ROS parameters and their defaults. run() and --ros-args -p override them.
DEFAULT_PARAMS = {
    "robot_ip": "192.168.1.254",
    "force_stop": True,
    "threshold": -1.0,         # N, required when force_stop is on, no safe default
    "hysteresis": 0.05,        # N
    "stale_s": 0.5,            # force signal timeout
    "resume_delay": 1.0,
    "speed_j": SPEED_J, "acc_j": ACC_J,
    "speed_l": SPEED_L, "acc_l": ACC_L,
    "pause_s": PAUSE_SECONDS,
    "gripper_s": GRIPPER_SECONDS,
    "contact_threshold": -1.0, # N, required when a step has "insert": True
    "search_step_mm": 1.0,     # x/z distance between search offsets
    "search_max_mm": 2.0,      # search up to this far from the nominal x/z
    "search_reset_mm": 1.0,    # this much further in: new search from there
    "search_feed_mm": 0.5,     # y to push further in during each slide
    "search_rot_deg": 0.0,     # wrist 3 turn, +/- on alternate slides
    "stop_distance": -1.0,     # m, insert: stop when /arduino_distance <= this; < 0 = off
    "log_dir": "",             # folder for the run log; "" = no log
    "log_label": "run",        # run folder name: <date-time>_<log_label>
}

# RTDE safety_mode values that mean "the robot may move": NORMAL, REDUCED.
OK_SAFETY_MODES = (1, 2)
ROBOT_STALE_S = 0.2            # robot timestamp frozen this long -> link dead
ARRIVE_Q_RAD = 1e-3
ARRIVE_POS_M = 0.002
ARRIVE_ROT_RAD = 0.01

# ROS base_link is the UR controller's "base" frame turned 180 deg about z.
BASE_FROM_BASE_LINK = Rotation.from_euler('z', 180, degrees=True)


def to_ur_pose(pose):
    """[x, y, z, roll, pitch, yaw(deg)] in base_link -> UR pose in base."""
    x, y, z, roll, pitch, yaw = pose
    rot = BASE_FROM_BASE_LINK * Rotation.from_euler(
        'xyz', [roll, pitch, yaw], degrees=True)
    return [-x, -y, z, *rot.as_rotvec()]


GRIPPER_CMD = {"close": 1, "open": 0}   # /gripper_cmd: 1 = holding the rod
NOT_MOVES = ("gripper", "pause")   # steps that don't move the robot
ACTIVE = ("MOVING", "PUSH", "SHIFT", "SETTLE")   # states the force stop guards


def parse_step(i, wp):
    step = _parse_step(i, wp)
    step["unless_empty"] = wp.get("unless_empty", False)
    return step


def _parse_step(i, wp):
    name = wp.get("name", f"#{i}")
    speed = wp.get("speed")
    if "joints" in wp:
        return {"name": name, "move": "joints", "speed": speed,
                "force_stop": wp.get("force_stop", True),
                "q": [math.radians(a) for a in wp["joints"]]}
    if wp.get("insert"):
        if "pose" not in wp:
            raise ValueError(f'step {name}: "insert" needs a "pose"')
        zones = [dict(z) for z in wp.get("zones", [])]
        for z in zones:
            keys = {"until_y", "speed", "threshold", "contact"}
            if not keys <= set(z) <= keys | {"search_step_mm", "search_max_mm"}:
                raise ValueError(f'step {name}: each zone needs exactly '
                                 '"until_y", "speed", "threshold", "contact" '
                                 '(+ optional "search_step_mm", "search_max_mm")')
            if not 0 <= z["contact"] < z["threshold"]:
                raise ValueError(f'step {name}: zone at y={z["until_y"]}: '
                                 'contact must be below threshold')
        check = wp.get("empty_check")
        if check is not None and set(check) != {"after_mm", "below", "goal_y",
                                                "stop_distance"}:
            raise ValueError(f'step {name}: "empty_check" needs exactly '
                             '"after_mm", "below", "goal_y", "stop_distance"')
        return {"name": name, "move": "insert", "speed": speed,
                "force_stop": True, "pose": to_ur_pose(wp["pose"]),
                "goal": wp["pose"][:3], "zones": zones, "empty_check": check}
    if "pose" in wp:
        return {"name": name, "move": "linear" if wp.get("linear") else "pose",
                "speed": speed, "pose": to_ur_pose(wp["pose"]),
                "force_stop": wp.get("force_stop", True)}
    if "gripper" in wp:
        if wp["gripper"] not in GRIPPER_CMD:
            raise ValueError(f'step {name}: "gripper" must be "open" or "close"')
        return {"name": name, "move": "gripper",
                "value": GRIPPER_CMD[wp["gripper"]]}
    if "pause" in wp:
        return {"name": name, "move": "pause", "seconds": float(wp["pause"])}
    raise ValueError(
        f'step {name}: needs one of "joints", "pose", "gripper" or "pause"')


def search_offsets(step_mm, max_mm):
    """x/z offsets in metres: (0, 0), then a square spiral, step_mm apart."""
    n = int(round(max_mm / step_mm))
    pts, x, z, run, d = [(0, 0)], 0, 0, 1, 0
    dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    while len(pts) < (2 * n + 1) ** 2:
        for _ in range(2):
            dx, dz = dirs[d % 4]
            for _ in range(run):
                x, z = x + dx, z + dz
                if abs(x) <= n and abs(z) <= n:
                    pts.append((x, z))
            d += 1
        run += 1
    return [(x * step_mm / 1000, z * step_mm / 1000) for x, z in pts]


class WaypointMove(Node):

    def __init__(self, steps, params=None):
        super().__init__("waypoint_move")
        params = params or {}
        unknown = set(params) - set(DEFAULT_PARAMS)
        if unknown:
            raise ValueError(f"unknown settings: {sorted(unknown)}")
        for key, default in {**DEFAULT_PARAMS, **params}.items():
            self.declare_parameter(key, default)
        p = {key: self.get_parameter(key).value for key in DEFAULT_PARAMS}
        ip = p["robot_ip"]
        self.use_force = p["force_stop"]
        self.thr = p["threshold"]
        self.hyst = p["hysteresis"]
        self.stale = p["stale_s"]
        self.resume_delay = p["resume_delay"]
        self.p = p
        if self.use_force and self.thr < 0:
            raise ValueError("set -p threshold:=<N, e.g. 5.0>, "
                             "or -p force_stop:=false to run without the sensor")

        self.steps = steps     # as given, for the log's meta.json
        self.t_start = time.strftime("%Y%m%d-%H%M%S")
        self.rows, self.events = [], []   # log, written by save_log()
        self.waypoints = [parse_step(i, wp)
                          for i, wp in enumerate(steps, start=1)]
        if any(wp["move"] == "insert" for wp in self.waypoints):
            if not self.use_force:
                self.get_logger().warn(
                    "insert without the force sensor: plain push, no search")
            elif not 0 <= p["contact_threshold"] < self.thr:
                raise ValueError("set contact_threshold (N), below threshold")
        self.search_max = p["search_max_mm"]
        self.offsets = search_offsets(p["search_step_mm"], self.search_max)

        self.get_logger().info(f"connecting to {ip}")
        self.rc = RTDEControlInterface(ip)
        self.rr = RTDEReceiveInterface(ip)
        self._check_reachable()

        self.idx = 0
        # WAIT, MOVING, PAUSE, DONE, FAULT; insert steps: PUSH, SHIFT, SETTLE
        self.state = "WAIT"
        self.search = None      # insert step: index of the current offset
        self.center = (0.0, 0.0)  # insert step: x/z the spiral is around
        self.contact_y = None   # insert step: y of the contact that began it
        self.feed = False       # insert step: is this slide feeding along y
        self.zone = None        # insert step: zone the push speed is from
        self.push_y0 = None     # insert step: y where it started
        self.peak = 0.0         # insert step: peak |force| so far
        self.checked = False    # insert step: empty check done
        self.final = False      # insert step: became the final push
        self.empty = False      # a push found the gripper empty (skip unless_empty)
        self.t_pause_end = 0.0
        self.force = None
        self.t_force = 0.0
        self.distance = None    # /arduino_distance, m
        self.t_distance = 0.0
        self.t_clear = None     # since when the force has been low enough
        self.force_raw = None   # /arduino_force_raw, N (log only)
        self.distance_raw = None   # /arduino_distance_raw, us (log only)
        self._last_rt = None
        self._t_rt = time.monotonic()
        self._t0 = time.monotonic()

        self.create_subscription(Float32, "arduino_force", self._on_force, 10)
        self.create_subscription(Float32, "arduino_distance", self._on_distance, 10)
        self.create_subscription(Float32, "arduino_force_raw", self._on_force_raw, 10)
        self.create_subscription(Float32, "arduino_distance_raw",
                                 self._on_distance_raw, 10)
        self.gripper_pub = self.create_publisher(Int32, "gripper_cmd", 10)
        self.create_timer(0.02, self._tick)
        if self.use_force:
            self.get_logger().info(
                f"force stop at {self.thr} N, waiting for /arduino_force")
        else:
            self.get_logger().warn("force stop DISABLED")

    # ---- checks ----------------------------------------------------------
    def _check_reachable(self):
        """Fail before moving if a pose has no IK solution or breaks limits."""
        for wp in self.waypoints:
            if wp["move"] in NOT_MOVES:
                continue
            if wp["move"] == "joints":
                ok = self.rc.isJointsWithinSafetyLimits(wp["q"])
            else:
                ok = (self.rc.isPoseWithinSafetyLimits(wp["pose"])
                      and self.rc.getInverseKinematicsHasSolution(wp["pose"]))
            if not ok:
                raise ValueError(f'waypoint {wp["name"]} is not reachable')

    def _force_ok(self):
        """May the current move start: signal fresh and force low long enough?"""
        if not self.use_force:
            return True
        now = time.monotonic()
        fresh = self.force is not None and now - self.t_force <= self.stale
        if not self.waypoints[self.idx]["force_stop"]:
            return fresh
        return (fresh and self.t_clear is not None
                and now - self.t_clear >= self.resume_delay)

    def _robot_ok(self):
        if not (self.rc.isConnected() and self.rr.isConnected()):
            return False
        now, rt = time.monotonic(), self.rr.getTimestamp()
        if rt != self._last_rt:
            self._last_rt, self._t_rt = rt, now
        if now - self._t_rt > ROBOT_STALE_S:
            return False
        return (self.rr.getSafetyMode() in OK_SAFETY_MODES
                and self.rc.isProgramRunning())

    def _reached(self, wp):
        if wp["move"] == "joints":
            q = self.rr.getActualQ()
            return max(abs(a - b) for a, b in zip(q, wp["q"])) < ARRIVE_Q_RAD
        pose = self.rr.getActualTCPPose()
        pos_err = math.dist(pose[:3], wp["pose"][:3])
        rot_err = (Rotation.from_rotvec(pose[3:]).inv()
                   * Rotation.from_rotvec(wp["pose"][3:])).magnitude()
        return pos_err < ARRIVE_POS_M and rot_err < ARRIVE_ROT_RAD

    # ---- actions ---------------------------------------------------------
    def _start_step(self):
        wp = self.waypoints[self.idx]
        if wp["unless_empty"] and self.empty:
            self._log("info", f'skip {wp["name"]} (gripper was empty)')
            self._pause(0.0)
            return
        if wp["move"] == "gripper" and not self._bridge_ready(self.gripper_pub):
            return
        self._log("info",
            f'[{self.idx + 1}/{len(self.waypoints)}] {wp["move"]}: {wp["name"]}')
        if wp["move"] == "gripper":
            if wp["value"] == GRIPPER_CMD["close"]:
                self.empty = False      # new grip (next rod, Y3): regrips run again
            self.gripper_pub.publish(Int32(data=wp["value"]))
            self._pause(self.p["gripper_s"])
            return
        if wp["move"] == "pause":
            self._pause(wp["seconds"])
            return
        if wp["move"] == "insert":
            if self.search is None:     # first try: nominal x/z, push
                self.search = 0
                self.push_y0, self.peak = self._tcp_base_link()[1], 0.0
                self._push()
                self._set_offsets()
            else:                       # resumed after a force stop
                self._next_offset()
            return
        if wp["move"] == "joints":
            ok = self.rc.moveJ(wp["q"], wp["speed"] or self.p["speed_j"],
                               self.p["acc_j"], True)
        elif wp["move"] == "pose":
            ok = self.rc.moveJ_IK(wp["pose"], wp["speed"] or self.p["speed_j"],
                                  self.p["acc_j"], True)
        else:
            ok = self.rc.moveL(wp["pose"], wp["speed"] or self.p["speed_l"],
                               self.p["acc_l"], True)
        if not ok:
            self._fault(f'move to {wp["name"]} rejected')
            return
        self.state = "MOVING"

    def _bridge_ready(self, pub):
        """Is arduino_bridge listening on this publisher's topic?

        With the force stop on, the Arduino is part of the setup, so wait for
        it (a lost command would leave the gripper or mass compensation
        in the wrong state). Without it (URSim), warn and go on.
        """
        if pub.get_subscription_count() > 0:
            return True
        topic = pub.topic_name
        if self.use_force:
            self.get_logger().warn(
                f"waiting for arduino_bridge to subscribe to {topic}",
                throttle_duration_sec=2.0)
            return False
        self._log("warn", f"no {topic} subscriber: skipped")
        return True

    def _pause(self, seconds):
        self.state = "PAUSE"
        self.t_pause_end = time.monotonic() + seconds

    def _stop_motion(self):
        idx = min(self.idx, len(self.waypoints) - 1)
        move = self.waypoints[idx]["move"]
        if self.state == "PUSH":
            self.rc.speedStop(DECEL_L)
        elif move in ("linear", "insert"):
            self.rc.stopL(DECEL_L)
        else:
            self.rc.stopJ(DECEL_J)

    # ---- insert search -----------------------------------------------------
    def _tcp_base_link(self):
        """Actual TCP position in base_link (UR base turned 180 deg about z)."""
        x, y, z = self.rr.getActualTCPPose()[:3]
        return -x, -y, z

    def _goal_y(self):
        """Insert goal y; the empty check's goal_y once it's the final push."""
        wp = self.waypoints[self.idx]
        return wp["empty_check"]["goal_y"] if self.final else wp["goal"][1]

    def _push_dir(self):
        """+1 or -1: which way along base_link y the goal lies."""
        goal_y = self._goal_y()
        return 1.0 if goal_y > self._tcp_base_link()[1] else -1.0

    def _set_offsets(self):
        """Search grid from the zone at the current y."""
        zone = self._limits()
        step = zone.get("search_step_mm", self.p["search_step_mm"])
        self.search_max = zone.get("search_max_mm", self.p["search_max_mm"])
        self.offsets = search_offsets(step, self.search_max)

    def _limits(self):
        """Insert: {"speed", "threshold", "contact"} at the TCP's current y."""
        wp = self.waypoints[self.idx]
        zone = {"speed": wp["speed"] or self.p["speed_l"],
                "threshold": self.thr,
                "contact": self.p["contact_threshold"]}
        y = self._tcp_base_link()[1]
        for zone in wp["zones"]:
            if self.push_dir * (y - zone["until_y"]) < 0:   # not past it yet
                break
        return zone

    def _push(self):
        """Push along y towards the goal with a speed command; _tick stops it."""
        self.push_dir = self._push_dir()
        self.zone = self._limits()
        v = self.zone["speed"] * self.push_dir
        self.push_v = [0.0, -v, 0.0, 0.0, 0.0, 0.0]   # base_link y = -UR y
        self.rc.speedL(self.push_v, self.p["acc_l"], SPEED_T)
        self.state = "PUSH"

    def _push_done(self):
        """Why the push is over ("y" or "distance"), or None."""
        goal_y = self._goal_y()
        if self.push_dir * (self._tcp_base_link()[1] - goal_y) >= 0:
            return "y"
        stop_d = (self.waypoints[self.idx]["empty_check"]["stop_distance"]
                  if self.final else self.p["stop_distance"])
        if (stop_d > 0 and self.distance is not None
                and time.monotonic() - self.t_distance <= self.stale
                and self.distance <= stop_d):
            return "distance"
        return None

    def _empty_check(self):
        """After after_mm of push: peak below `below` -> final push."""
        check = self.waypoints[self.idx]["empty_check"]
        if check is None or self.checked:
            return
        pushed = abs(self._tcp_base_link()[1] - self.push_y0) * 1000
        if pushed < check["after_mm"]:
            return
        self.checked = True
        if self.peak < check["below"]:
            self.empty = self.final = True
            self._log("info",
                f'peak {self.peak:.2f} N < {check["below"]} N over {pushed:.0f} mm: '
                f'gripper empty, final push to y={check["goal_y"]}')
            self._push()
        else:
            self._log("info",
                f'peak {self.peak:.2f} N over {pushed:.0f} mm: rod gripped')

    def _offset(self):
        """x/z offset from the goal of the current search point."""
        dx, dz = self.offsets[self.search]
        return self.center[0] + dx, self.center[1] + dz

    def _on_contact(self):
        """Contact while pushing: a new search if it got further in, then
        the next offset."""
        self.rc.speedStop(DECEL_L)
        y = self._tcp_base_link()[1]
        self._log("info", f"contact at y={y:.4f} m (force={self.force:.2f} N)")
        reset = self.p["search_reset_mm"] / 1000
        if (self.contact_y is None
                or self.push_dir * (y - self.contact_y) >= reset):
            if self.contact_y is not None:
                # Inside the hole (zone with its own grid) keep the centre:
                # the rod can't move far sideways, re-centring walked it
                # 1.2 mm off and jammed it (Y2)
                kept = "search_step_mm" in self._limits()
                if not kept:
                    self.center = self._offset()
                self._log("info",
                    "further into the hole: new search around "
                    f"x={self.center[0] * 1000:+.1f} "
                    f"z={self.center[1] * 1000:+.1f} mm"
                    + (" (kept, in the hole)" if kept else ""))
            self.search = 0
            self.contact_y = y
            self._set_offsets()
        self._next_offset()

    def _next_offset(self):
        """Slide in x/z (and feed in y) to the next search offset, turning the
        last joint +-search_rot_deg on alternate slides."""
        wp = self.waypoints[self.idx]
        self.search += 1
        if self.search >= len(self.offsets):
            self._fault(f'{wp["name"]}: no opening within '
                        f'+-{self.search_max} mm')
            return
        dx, dz = self._offset()
        gx, gy, gz = wp["goal"]
        y = y_now = self._tcp_base_link()[1]
        # Feed further in while sliding, unless already pressed to threshold.
        # Inside the hole (zone with its own grid) feed by force instead:
        # in below contact, hold between contact and threshold, back off at
        # threshold; feeding while pressed ratcheted it up to 11-19 N (Y2)
        lim, size = self._limits(), abs(self.force)
        feed_m = self.p["search_feed_mm"] / 1000
        if size < lim["threshold"] - self.hyst:
            step, how = feed_m, "feed"
            if "search_step_mm" in lim and size >= lim["contact"] - self.hyst:
                step, how = 0.0, "hold"
        elif "search_step_mm" in lim:
            step, how = -feed_m, "back off"
        else:
            step, how = 0.0, "no feed"
        self.feed = step > 0   # a feeding slide stops at threshold
        y += self.push_dir * step
        if self.push_dir * (y - gy) > 0:   # not past the goal
            y = gy
        # Turn about the tool z axis = wrist 3 alone when the TCP is on it
        rot = self.p["search_rot_deg"] * (1 if self.search % 2 else -1)
        rotvec = (Rotation.from_rotvec(wp["pose"][3:])
                  * Rotation.from_euler('z', rot, degrees=True)).as_rotvec()
        target = [-(gx + dx), -y, gz + dz, *rotvec]   # UR base
        self._log("warn",
            f"search offset {self.search}/{len(self.offsets) - 1} at y={y_now:.4f} m: "
            f"x={dx * 1000:+.1f} z={dz * 1000:+.1f} mm rot={rot:+.1f} deg "
            f"{how} (force={self.force:.2f} N)")
        if not self.rc.moveL(target, SHIFT_SPEED, SHIFT_ACC, True):
            self._fault("search move rejected")
            return
        self.state = "SHIFT"

    def _force_stop(self, why):
        self._stop_motion()
        self.state = "WAIT"
        self._log("warn", f"stopped: {why} (force={self.force:.2f} N)")

    def _fault(self, why):
        try:
            self._stop_motion()
        except Exception:
            pass
        self.state = "FAULT"
        self._log("error", f"FAULT: {why}; restart the node to continue")

    # ---- log ---------------------------------------------------------------
    def _log(self, level, text):
        """Log a line (info / warn / error) and keep it as a run-log event."""
        # One call per severity, each on its own line: rclpy ties a severity
        # to the calling line and raises if one line logs at two severities.
        if level == "info":
            self.get_logger().info(text)
        elif level == "warn":
            self.get_logger().warning(text)
        else:
            self.get_logger().error(text)
        try:                   # a log bug must never stop the run
            idx = min(self.idx, len(self.waypoints) - 1)
            try:
                t = self.rr.getTimestamp()
            except Exception:  # link gone (FAULT): host_t still orders it
                t = ""
            self.events.append({
                "t": t,
                "host_t": round(time.monotonic() - self._t0, 4),
                "step": idx + 1, "step_name": self.waypoints[idx]["name"],
                "level": level, "text": text})
        except Exception:
            pass

    def _log_row(self):
        """One ticks.csv row; add columns here."""
        now = time.monotonic()
        wp = self.waypoints[self.idx]
        x, y, z = self._tcp_base_link()
        vx, vy, vz = self.rr.getActualTCPSpeed()[:3]
        inserting = wp["move"] == "insert" and self.push_y0 is not None
        zone = self.zone if inserting else {}
        self.rows.append({
            "t": self.rr.getTimestamp(),             # robot clock, s
            "host_t": round(now - self._t0, 4),      # s since start
            "step": self.idx + 1, "step_name": wp["name"], "state": self.state,
            "x": x, "y": y, "z": z,                  # base_link, m
            "vx": -vx, "vy": -vy, "vz": vz,          # base_link, m/s
            "force": self.force, "force_raw": self.force_raw,
            "force_age": round(now - self.t_force, 4),
            "distance": self.distance, "distance_raw": self.distance_raw,
            "distance_age": round(now - self.t_distance, 4),
            "zone": wp["zones"].index(zone) if zone in wp.get("zones", []) else "",
            "threshold": zone.get("threshold", ""),
            "contact": zone.get("contact", ""),
            "search": self.search if inserting else "",
            "peak": self.peak if inserting else "",
        })

    def save_log(self, end):
        """Write the run log (if log_dir is set); end = DONE / FAULT / stopped."""
        if not self.p["log_dir"] or not self.rows:   # off, or never ran a tick
            return
        out = Path(self.p["log_dir"]) / f'{self.t_start}_{self.p["log_label"]}'
        out.mkdir(parents=True, exist_ok=True)
        for name, rows in (("ticks.csv", self.rows), ("events.csv", self.events)):
            if rows:
                with open(out / name, "w", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=list(rows[0]))
                    w.writeheader()
                    w.writerows(rows)
        try:
            commit = subprocess.run(
                ["git", "describe", "--always", "--dirty"], capture_output=True,
                text=True, cwd=Path(__file__).parent).stdout.strip()
        except Exception:
            commit = ""
        meta = {"label": self.p["log_label"], "start": self.t_start,
                "end": time.strftime("%Y%m%d-%H%M%S"), "end_state": end,
                "commit": commit, "params": self.p, "steps": self.steps}
        (out / "meta.json").write_text(json.dumps(meta, indent=1, default=str))
        self.get_logger().info(f"log written to {out}")

    # ---- callbacks -------------------------------------------------------
    def _on_force_raw(self, msg):
        self.force_raw = msg.data

    def _on_distance_raw(self, msg):
        self.distance_raw = msg.data

    def _on_distance(self, msg):
        self.distance, self.t_distance = msg.data, time.monotonic()

    def _on_force(self, msg):
        now = time.monotonic()
        self.force, self.t_force = msg.data, now
        if self.push_y0 is not None:
            self.peak = max(self.peak, abs(msg.data))
        size = abs(msg.data)   # signed: a sideways hit can read either way
        if size >= self.thr - self.hyst:
            self.t_clear = None
        elif self.t_clear is None:
            self.t_clear = now
        # Stop here, not in the timer, to save up to one timer period.
        if not (self.use_force and self.state in ACTIVE):
            return
        if self.state == "MOVING":
            if self.waypoints[self.idx]["force_stop"] and size >= self.thr:
                self._force_stop("force over threshold")
            return
        lim = self._limits()   # insert: thresholds at the current y
        if size >= lim["threshold"]:
            if self.state == "PUSH":
                # Jumped past the contact in one sample (10 Hz): still a
                # contact (new search, zone grid); the slide won't feed (Y2)
                self._on_contact()
            elif self.state != "SHIFT" or self.feed:
                # No backoff: slide on to the next offset (no feed)
                self._stop_motion()
                self._next_offset()
        elif self.state == "PUSH" and size >= lim["contact"]:
            self._on_contact()

    def _tick(self):
        if self.state in ("DONE", "FAULT"):
            return
        if not self._robot_ok():
            self._fault("robot link lost, protective/emergency stop, "
                        "or control script not running")
            return
        if self.p["log_dir"]:
            try:
                self._log_row()
            except Exception as e:   # a log bug must never stop the run
                self.get_logger().error(f"run log row failed: {e!r}",
                                        throttle_duration_sec=5.0)

        if self.state in ACTIVE:
            if self.use_force and time.monotonic() - self.t_force > self.stale:
                self._force_stop("force signal stale")
                return
        if self.state == "PUSH":
            self._empty_check()
            why = self._push_done()
            if why:
                self.rc.speedStop(DECEL_L)
                d = "-" if self.distance is None else f"{self.distance * 1000:.1f} mm"
                self._log("info",
                    f"inserted after {self.search} search offset(s), stopped by {why}: "
                    f"y={self._tcp_base_link()[1]:.4f} m, distance={d}")
                self._pause(self.p["pause_s"])
            elif self._limits() != self.zone:   # entered the next zone
                self._push()
                self._log("info",
                    f'zone until y={self.zone["until_y"]}: '
                    f'{self.zone["speed"]} m/s, threshold '
                    f'{self.zone["threshold"]} N, contact {self.zone["contact"]} N')
            return
        if self.state == "SHIFT":
            if not self.rc.getAsyncOperationProgressEx().isAsyncOperationRunning():
                self.state = "SETTLE"
                self.t_pause_end = time.monotonic() + SETTLE_SECONDS
            return
        if self.state == "SETTLE":
            if time.monotonic() >= self.t_pause_end:
                if abs(self.force) < self._limits()["contact"] - self.hyst:
                    self._push()            # clear of what it hit: push on
                else:
                    self._next_offset()     # still touching: next offset
            return
        if self.state == "MOVING":
            if self.rc.getAsyncOperationProgressEx().isAsyncOperationRunning():
                return
            wp = self.waypoints[self.idx]
            if self._reached(wp):
                self._pause(self.p["pause_s"])
            elif self.rc.isSteady():
                self._fault(f'move to {wp["name"]} ended away from the target')

        elif self.state == "PAUSE":
            if time.monotonic() >= self.t_pause_end:
                self.idx += 1
                self.search = None
                self.center, self.contact_y = (0.0, 0.0), None
                self.push_y0, self.checked, self.final = None, False, False
                if self.idx >= len(self.waypoints):
                    self.state = "DONE"
                    self._log("info", "all steps completed")
                else:
                    self.state = "WAIT"

        elif self.state == "WAIT" and (
                self.waypoints[self.idx]["move"] in NOT_MOVES
                or (self.waypoints[self.idx]["unless_empty"] and self.empty)
                or self._force_ok()):   # a skipped step needn't wait for low force
            self._start_step()

    def shutdown(self):
        for call in (self._stop_motion, self.rc.stopScript,
                     self.rc.disconnect, self.rr.disconnect):
            try:
                call()
            except Exception:
                pass


def run(steps, **params):
    """Run `steps` (list of step dicts, see the top of this file).

    params override DEFAULT_PARAMS, e.g. run(steps, robot_ip="127.0.0.1",
    threshold=512); --ros-args -p ... on the command line overrides both.
    """
    rclpy.init()
    node = None
    try:
        node = WaypointMove(steps, params)
        while rclpy.ok() and node.state not in ("DONE", "FAULT"):
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            # Log first: the RTDE shutdown can hang on a dead link (then the
            # run gets killed and the log was lost). DONE / FAULT have
            # already stopped the robot; Ctrl+C: stop it first.
            end = node.state if node.state in ("DONE", "FAULT") else "stopped"
            if end == "stopped":
                try:
                    node._stop_motion()
                except Exception:
                    pass
            try:
                node.save_log(end)
            except Exception as e:
                print(f"run log not written: {e}")
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    run(WAYPOINTS * REPEAT)


if __name__ == "__main__":
    main()
