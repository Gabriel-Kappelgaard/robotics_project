#!/usr/bin/env python3
"""
Run a list of steps (moves, gripper, pauses, inserts) on a UR robot over RTDE.

main.py builds the step list and calls run(). Talks to the robot directly
with ur_rtde: no ur_robot_driver or MoveIt (and ur_robot_driver must NOT be
controlling the robot at the same time). There is no collision checking.

Steps, each a dict with a "name" and ONE of:

    "pose":    [x, y, z, roll, pitch, yaw]   TCP in base_link (the ROS frame,
               as in RViz), metres and degrees. Moves in joint space
               (moveJ_IK); add "linear": True for a straight line (moveL).
    "joints":  [base, shoulder, elbow, wrist1, wrist2, wrist3], degrees.
    "gripper": "close" or "open". Publishes 1 / 0 on /gripper_cmd;
               arduino_bridge sends it to the Arduino.
    "pause":   seconds to wait.

A move may add "speed" (rad/s joint moves, m/s linear moves).

Force stop: listens on /arduino_force (N, from arduino_bridge). When |force|
reaches `threshold` the move stops; once it has stayed below
`threshold - hysteresis` for `resume_delay` s, the robot continues to the
same step. No force message for `stale_s` also stops it. Gripper and pause
steps don't wait for a low force.

Insert: a "pose" step with "insert": True and "zones" (see main.py) pushes
the tool along base_link y with a speed command (speedL) until it reaches the
pose's y. The pose's x and z are the nominal hole position. The zone at the
current y sets the push speed, `threshold` and `contact` force. At `contact`
it stops and slides in x/z to the next point of a square spiral around the
hole (search_step_mm apart, up to search_max_mm), feeding `search_feed_mm`
further in and turning the last joint +-`search_rot_deg` on alternate slides.
After SETTLE_SECONDS: force low -> push on; still touching -> next point;
no point left -> FAULT. A contact `search_reset_mm` further in than the one
that started the search starts a new search from there. In an "in_hole" zone
the search keeps its centre and feeds by force (in below `contact`, hold
between `contact` and `threshold`, back off at `threshold`).

Log: with `log_dir` set, every 20 ms tick adds a row (robot time, TCP
position/speed in base_link, forces, step, state, zone, search) and every
log line an event. Written at the end (DONE, FAULT or Ctrl+C) to
<log_dir>/<YYYYmmdd-HHMMSS>_<log_label>/: ticks.csv, events.csv, meta.json.
Plot with tools/plot_cycle.py.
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


# Fixed tuning (main.py sets the rest through run())
DECEL_J, DECEL_L = 2.0, 2.0    # rad/s^2, m/s^2   used when the force stop hits
SHIFT_SPEED, SHIFT_ACC = 0.01, 0.2    # m/s, m/s^2  sliding to a search offset
SETTLE_SECONDS = 0.2           # after sliding, before judging the force (>= 1 new HX711 sample)
# speedL's time argument. ur_rtde's speed thread on the robot calls
# speedl(..., t=SPEED_T) in a loop; with time 0 it calls speedl without t,
# the loop never yields and the controller stops with C271A1 (low level
# real-time thread). The thread keeps moving on its own until speedStop.
SPEED_T = 0.1

# ROS parameters and their defaults. run() and --ros-args -p override them.
DEFAULT_PARAMS = {
    "robot_ip": "192.168.1.254",
    "force_stop": True,
    "threshold": -1.0,         # N, required when force_stop is on, no safe default
    "hysteresis": 0.05,        # N
    "stale_s": 0.5,            # force signal timeout
    "resume_delay": 1.0,       # s
    "speed_j": 0.5, "acc_j": 0.5,     # rad/s, rad/s^2   joint moves
    "speed_l": 0.1, "acc_l": 0.2,     # m/s, m/s^2       linear moves
    "pause_s": 0.5,            # pause after each move
    "gripper_s": 1.0,          # wait after a gripper step
    "search_reset_mm": 1.0,    # this much further in: new search from there
    "search_feed_mm": 0.5,     # y to push further in during each slide
    "search_rot_deg": 0.0,     # wrist 3 turn, +/- on alternate slides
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
ZONE_KEYS = {"until_y", "speed", "threshold", "contact",
             "search_step_mm", "search_max_mm"}


def parse_step(i, wp):
    name = wp.get("name", f"#{i}")
    speed = wp.get("speed")
    if "joints" in wp:
        return {"name": name, "move": "joints", "speed": speed,
                "q": [math.radians(a) for a in wp["joints"]]}
    if wp.get("insert"):
        zones = wp.get("zones")
        if "pose" not in wp or not zones:
            raise ValueError(f'step {name}: "insert" needs a "pose" and "zones"')
        for z in zones:
            if not ZONE_KEYS <= set(z) <= ZONE_KEYS | {"in_hole"}:
                raise ValueError(f'step {name}: each zone needs {sorted(ZONE_KEYS)} '
                                 '(+ optional "in_hole")')
            if not 0 <= z["contact"] < z["threshold"]:
                raise ValueError(f'step {name}: zone at y={z["until_y"]}: '
                                 'contact must be below threshold')
        return {"name": name, "move": "insert", "pose": to_ur_pose(wp["pose"]),
                "goal": wp["pose"][:3], "zones": zones}
    if "pose" in wp:
        return {"name": name, "move": "linear" if wp.get("linear") else "pose",
                "speed": speed, "pose": to_ur_pose(wp["pose"])}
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
        if not self.use_force and any(wp["move"] == "insert" for wp in self.waypoints):
            self.get_logger().warn(
                "insert without the force sensor: plain push, no search")
        self.offsets, self.search_max = [], 0.0   # set by _set_offsets()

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
        self.peak = 0.0         # insert step: peak |force| so far (log)
        self.t_pause_end = 0.0
        self.force = None
        self.t_force = 0.0
        self.distance = None    # /arduino_distance, m (log only)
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
        if wp["move"] == "gripper" and not self._bridge_ready(self.gripper_pub):
            return
        self._log("info",
            f'[{self.idx + 1}/{len(self.waypoints)}] {wp["move"]}: {wp["name"]}')
        if wp["move"] == "gripper":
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
        return self.waypoints[self.idx]["goal"][1]

    def _push_dir(self):
        """+1 or -1: which way along base_link y the goal lies."""
        return 1.0 if self._goal_y() > self._tcp_base_link()[1] else -1.0

    def _set_offsets(self):
        """Search grid from the zone at the current y."""
        zone = self._limits()
        self.search_max = zone["search_max_mm"]
        self.offsets = search_offsets(zone["search_step_mm"], self.search_max)

    def _limits(self):
        """Insert: the zone at the TCP's current y."""
        zones = self.waypoints[self.idx]["zones"]
        y = self._tcp_base_link()[1]
        for zone in zones:
            if self.push_dir * (y - zone["until_y"]) < 0:   # not past it yet
                return zone
        return zones[-1]

    def _push(self):
        """Push along y towards the goal with a speed command; _tick stops it."""
        self.push_dir = self._push_dir()
        self.zone = self._limits()
        v = self.zone["speed"] * self.push_dir
        self.push_v = [0.0, -v, 0.0, 0.0, 0.0, 0.0]   # base_link y = -UR y
        self.rc.speedL(self.push_v, self.p["acc_l"], SPEED_T)
        self.state = "PUSH"

    def _push_done(self):
        """Has the TCP reached the goal y?"""
        return self.push_dir * (self._tcp_base_link()[1] - self._goal_y()) >= 0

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
                # Inside the hole keep the centre:
                # the rod can't move far sideways, re-centring walked it
                # 1.2 mm off and jammed it (Y2)
                kept = self._limits().get("in_hole", False)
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
        # Inside the hole feed by force instead:
        # in below contact, hold between contact and threshold, back off at
        # threshold; feeding while pressed ratcheted it up to 11-19 N (Y2)
        lim, size = self._limits(), abs(self.force)
        feed_m = self.p["search_feed_mm"] / 1000
        if size < lim["threshold"] - self.hyst:
            step, how = feed_m, "feed"
            if lim.get("in_hole") and size >= lim["contact"] - self.hyst:
                step, how = 0.0, "hold"
        elif lim.get("in_hole"):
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
            if size >= self.thr:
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
            if self._push_done():
                self.rc.speedStop(DECEL_L)
                d = "-" if self.distance is None else f"{self.distance * 1000:.1f} mm"
                self._log("info",
                    f"inserted after {self.search} search offset(s), stopped by y: "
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
                self.push_y0 = None
                if self.idx >= len(self.waypoints):
                    self.state = "DONE"
                    self._log("info", "all steps completed")
                else:
                    self.state = "WAIT"

        elif self.state == "WAIT" and (
                self.waypoints[self.idx]["move"] in NOT_MOVES or self._force_ok()):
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
    threshold=5.0); --ros-args -p ... on the command line overrides both.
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
