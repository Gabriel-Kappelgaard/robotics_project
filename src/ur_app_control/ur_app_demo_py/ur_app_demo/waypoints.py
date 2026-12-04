#!/usr/bin/env python3
"""
Move a UR robot through a list of absolute waypoints using ur_rtde.

Visits every entry in WAYPOINTS, top to bottom. Talks to the robot directly
over RTDE: no ur_robot_driver and no MoveIt are needed (and ur_robot_driver
must NOT be controlling the robot at the same time).

Force stop: the node listens on /arduino_force (std_msgs/Int32 in mN, published by
arduino_bridge). When the value reaches `threshold` the robot is stopped. Once
it has stayed below `threshold - hysteresis` for `resume_delay` seconds, the
robot continues to the SAME waypoint.

Run:
    ros2 run ur_app_demo waypoints --ros-args \
        -p robot_ip:=<ip> -p threshold:=<value>
    ros2 run ur_app_demo waypoints --ros-args \
        -p robot_ip:=<ip> -p force_stop:=false      # no force sensor

Each waypoint has a "name" and EITHER a "pose" OR "joints":

    "pose":   [x, y, z, roll, pitch, yaw]   TCP in base_link (the ROS frame)
              x, y, z in metres, roll/pitch/yaw in degrees
              add "linear": True for a straight-line move (moveL),
              otherwise the robot moves linearly in joint space (moveJ_IK)
    "joints": [base, shoulder, elbow, wrist1, wrist2, wrist3]
              all in degrees

The TCP is whatever is configured on the robot; with a zero TCP offset (the
URSim default) it is tool0.
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface
from scipy.spatial.transform import Rotation
from std_msgs.msg import Int32


# ---------------------------------------------------------------------------
# EDIT HERE
# ---------------------------------------------------------------------------
WAYPOINTS = [
    {"name": "home",    "joints": [275, -80, -65, -130, 90, 0]},
    #{"name": "point_A", "pose": [0.40,  0.20, 0.43, 180, 0, 0], "linear": False},
    #{"name": "point_B", "pose": [0.40, -0.20, 0.40, 180, 0, 0], "linear": False},
    #{"name": "point_C", "pose": [0.30,  0.10, 0.25, 180, 0, 0], "linear": False},
    #{"name": "point_D", "pose": [0.30, -0.10, 0.30, 180, 0, 0], "linear": False},
    #{"name": "point_E", "pose": [0.45,  0.00, 0.35, 180, 0, 0], "linear": False},
    # {"name": "home",    "joints": [0, -90, 90, -90, -90, 0]},
]
REPEAT = 1                    # run the whole list this many times (force stop test)

SPEED_J, ACC_J = 0.5, 0.5      # rad/s, rad/s^2   joint moves (moveJ, moveJ_IK)
SPEED_L, ACC_L = 0.10, 0.20    # m/s, m/s^2       linear moves (moveL)
DECEL_J, DECEL_L = 2.0, 2.0    # rad/s^2, m/s^2   used when the force stop hits
PAUSE_SECONDS = 0.5            # pause at each waypoint
# ---------------------------------------------------------------------------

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


def parse_waypoint(i, wp):
    name = wp.get("name", f"#{i}")
    if "joints" in wp:
        return {"name": name, "move": "joints",
                "q": [math.radians(a) for a in wp["joints"]]}
    if "pose" in wp:
        return {"name": name, "move": "linear" if wp.get("linear") else "pose",
                "pose": to_ur_pose(wp["pose"])}
    raise ValueError(f'waypoint {name}: needs either "joints" or "pose"')


class WaypointMove(Node):

    def __init__(self):
        super().__init__("waypoint_move")
        self.declare_parameter("robot_ip", "192.168.1.254")
        self.declare_parameter("force_stop", True)
        self.declare_parameter("threshold", -1)       # required, no safe default
        self.declare_parameter("hysteresis", 50)
        self.declare_parameter("stale_s", 0.5)        # force signal timeout
        self.declare_parameter("resume_delay", 1.0)
        ip = self.get_parameter("robot_ip").value
        self.use_force = self.get_parameter("force_stop").value
        self.thr = self.get_parameter("threshold").value
        self.hyst = self.get_parameter("hysteresis").value
        self.stale = self.get_parameter("stale_s").value
        self.resume_delay = self.get_parameter("resume_delay").value
        if self.use_force and self.thr < 0:
            raise ValueError("set -p threshold:=<value>, "
                             "or -p force_stop:=false to run without the sensor")

        self.waypoints = [parse_waypoint(i, wp)
                          for i, wp in enumerate(WAYPOINTS * REPEAT, start=1)]

        self.get_logger().info(f"connecting to {ip}")
        self.rc = RTDEControlInterface(ip)
        self.rr = RTDEReceiveInterface(ip)
        self._check_reachable()

        self.idx = 0
        self.state = "WAIT"     # WAIT, MOVING, PAUSE, DONE, FAULT
        self.t_pause_end = 0.0
        self.force = None
        self.t_force = 0.0
        self.t_clear = None     # since when the force has been low enough
        self._last_rt = None
        self._t_rt = time.monotonic()

        self.create_subscription(Int32, "arduino_force", self._on_force, 10)
        self.create_timer(0.02, self._tick)
        if self.use_force:
            self.get_logger().info(
                f"force stop at {self.thr}, waiting for /arduino_force")
        else:
            self.get_logger().warn("force stop DISABLED")

    # ---- checks ----------------------------------------------------------
    def _check_reachable(self):
        """Fail before moving if a pose has no IK solution or breaks limits."""
        for wp in self.waypoints:
            if wp["move"] == "joints":
                ok = self.rc.isJointsWithinSafetyLimits(wp["q"])
            else:
                ok = (self.rc.isPoseWithinSafetyLimits(wp["pose"])
                      and self.rc.getInverseKinematicsHasSolution(wp["pose"]))
            if not ok:
                raise ValueError(f'waypoint {wp["name"]} is not reachable')

    def _force_ok(self):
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
    def _start_move(self):
        wp = self.waypoints[self.idx]
        self.get_logger().info(
            f'[{self.idx + 1}/{len(self.waypoints)}] moving to {wp["name"]}')
        if wp["move"] == "joints":
            ok = self.rc.moveJ(wp["q"], SPEED_J, ACC_J, True)
        elif wp["move"] == "pose":
            ok = self.rc.moveJ_IK(wp["pose"], SPEED_J, ACC_J, True)
        else:
            ok = self.rc.moveL(wp["pose"], SPEED_L, ACC_L, True)
        if not ok:
            self._fault(f'move to {wp["name"]} rejected')
            return
        self.state = "MOVING"

    def _stop_motion(self):
        if self.waypoints[self.idx]["move"] == "linear":
            self.rc.stopL(DECEL_L)
        else:
            self.rc.stopJ(DECEL_J)

    def _force_stop(self, why):
        self._stop_motion()
        self.state = "WAIT"
        self.get_logger().warn(f"stopped: {why} (force={self.force})")

    def _fault(self, why):
        try:
            self._stop_motion()
        except Exception:
            pass
        self.state = "FAULT"
        self.get_logger().error(f"FAULT: {why}; restart the node to continue")

    # ---- callbacks -------------------------------------------------------
    def _on_force(self, msg):
        now = time.monotonic()
        self.force, self.t_force = msg.data, now
        if msg.data >= self.thr - self.hyst:
            self.t_clear = None
        elif self.t_clear is None:
            self.t_clear = now
        # Stop here, not in the timer, to save up to one timer period.
        if (self.use_force and self.state == "MOVING"
                and msg.data >= self.thr):
            self._force_stop("force over threshold")

    def _tick(self):
        if self.state in ("DONE", "FAULT"):
            return
        if not self._robot_ok():
            self._fault("robot link lost, protective/emergency stop, "
                        "or control script not running")
            return

        if self.state == "MOVING":
            if self.use_force and time.monotonic() - self.t_force > self.stale:
                self._force_stop("force signal stale")
                return
            if self.rc.getAsyncOperationProgressEx().isAsyncOperationRunning():
                return
            wp = self.waypoints[self.idx]
            if self._reached(wp):
                self.state = "PAUSE"
                self.t_pause_end = time.monotonic() + PAUSE_SECONDS
            elif self.rc.isSteady():
                self._fault(f'move to {wp["name"]} ended away from the target')

        elif self.state == "PAUSE":
            if time.monotonic() >= self.t_pause_end:
                self.idx += 1
                if self.idx >= len(self.waypoints):
                    self.state = "DONE"
                    self.get_logger().info("all waypoints completed")
                else:
                    self.state = "WAIT"

        elif self.state == "WAIT" and self._force_ok():
            self._start_move()

    def shutdown(self):
        for call in (self._stop_motion, self.rc.stopScript,
                     self.rc.disconnect, self.rr.disconnect):
            try:
                call()
            except Exception:
                pass


def main():
    rclpy.init()
    node = None
    try:
        node = WaypointMove()
        while rclpy.ok() and node.state not in ("DONE", "FAULT"):
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
