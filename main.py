#!/usr/bin/env python3
"""
Pick and place with the UR5e.

Run (from ~/robotics_project, with arduino_bridge running):
    python3 main.py

Edit the settings and the STEPS list below and run again; no rebuild needed.
Each step is done in order, top to bottom. Kinds of steps:

    {"name": "...", "joints": [base, shoulder, elbow, wrist1, wrist2, wrist3]}
        move to joint angles, in degrees
    {"name": "...", "pose": [x, y, z, roll, pitch, yaw]}
        move the tool to a position (metres) and orientation (degrees),
        in the ROS base_link frame as shown in RViz
    {"name": "...", "pose": [...], "linear": True}
        same, but in a straight line (use this to go down and up)
    {"name": "...", "pose": [...], "insert": True}
        push straight along y (speed command) until the pose's y is reached;
        on contact (CONTACT_THRESHOLD) slide in x/z, SEARCH_STEP_MM at a time
        in a spiral around the pose's x/z (up to SEARCH_MAX_MM), and push on
        once clear of what it hit; each slide also pushes SEARCH_FEED_MM
        further in (none once the force is at THRESHOLD: no backoff, it just
        slides on) and turns the last joint +-SEARCH_ROT_DEG (alternate
        slides); a contact SEARCH_RESET_MM further in starts a new search
        around where it got to
    {"name": "...", "pose": [...], "insert": True, "zones": INSERT_ZONES}
        same, with the push speed and both thresholds set by how far in the
        rod is (see INSERT_ZONES)
    {"name": "...", "gripper": "close"}   or   "open"
    {"name": "...", "pause": 2.0}
        wait, in seconds

A move can also have "speed" to override the speed below for that one step,
e.g. {"name": "down", "pose": PICK, "linear": True, "speed": 0.03}, and
"force_stop": False to ignore the force for that move (a dead sensor still
stops it).

The force sensor has a fixed calibrated zero and removes the gripper's (and
rod's, once gripped) own weight itself: no tare steps.


The robot stops when the force sensor reads THRESHOLD or more and continues
to the same step when the force is low again.
There is NO collision checking: check every path before running it.
"""
import sys
from pathlib import Path

# Use the waypoints code straight from src/, so edits there need no rebuild.
sys.path.insert(0, str(Path(__file__).parent / "src/ur_app_control/ur_app_demo_py"))
from ur_app_demo.waypoints import run  # noqa: E402


# ---------------------------------------------------------------------------
# SETTINGS
# ---------------------------------------------------------------------------
ROBOT_IP = "192.168.1.254" # URSim: 127.0.0.1, real robot: its IP address "192.168.1.254"
FORCE_STOP = True          # False: run without the force sensor (URSim)
THRESHOLD = 5.0             # N, stop at this force or above
CONTACT_THRESHOLD = 4.0     # N, insert: contact, search (must be below THRESHOLD)
SEARCH_STEP_MM = 0.25       # insert: x/z step between search offsets
SEARCH_MAX_MM = 1.0        # insert: search up to this far from the hole's x/z
SEARCH_RESET_MM = 1.0      # insert: this much further in, start a new search
SEARCH_FEED_MM = 0.25      # insert: push this much further in during each slide
SEARCH_ROT_DEG = 0.5       # insert: turn the last joint +-this on alternate slides
# Insert stops at INSERT_STOP_Y (robot, precise) or when the distance sensor
# reads INSERT_STOP_DISTANCE or less, whichever first (docs/C5_distance_sensor).
# Both = the rod sticks out 25 mm. Teach: put the rod at 25 mm by hand, read
# y on the pendant / RViz and `ros2 topic echo /arduino_distance`.
# Sensor fit valid >= ~0.070 m. -1 = sensor stop off.
INSERT_STOP_Y = 0.053        # m, base_link y; C5 set 2, 25 mm point (UR y -0.05304)
INSERT_STOP_DISTANCE = 0.031  # m, /arduino_distance at the same point (178.8 us)

JOINT_SPEED = 2.0          # rad/s     moves without "linear"
JOINT_ACC = 1.0            # rad/s^2
LINEAR_SPEED = 1.0        # m/s       straight-line moves
LINEAR_ACC = 0.6          # m/s^2
PAUSE_AFTER_MOVE = 0.1     # s, short stop after every move
GRIPPER_TIME = 1.0         # s, wait for the gripper to open or close

# ---------------------------------------------------------------------------
# POSITIONS   [x, y, z, roll, pitch, yaw]   metres, degrees
# roll=180, pitch=0, yaw=0 points the tool straight down.
# ---------------------------------------------------------------------------
HOME = [-0.314, 0.325, 0.18, -180, 0, 0.0]            # joint angles, degrees

ABOVE_PICK = [-0.314, 0.325, 0.18, -180, 0, 0.0]
PICK = [-0.314, 0.325, 0.132, -180, 0, 0.0]

ALIGN_HOLE = [-0.369, 0.163, 0.176, -180.0, -0.0, -90.0]
INSERTED_IN_HOLE = [-0.369, INSERT_STOP_Y, 0.176, -180.0, -0.0, -90.0]

ABOVE_HOLE = [-0.369, INSERT_STOP_Y, 0.241, -180.0, -0.0, -90.0]

# Insert speed and force limits by depth, in push order (y goes from
# ALIGN_HOLE's 0.163 down to INSERTED_IN_HOLE's 0.043). A zone applies until
# the TCP passes its until_y; past the last one, the last zone applies.
#   until_y: m (base_link y)   speed: m/s   threshold, contact: N
# TODO tune: these all equal the current settings.
INSERT_ZONES = [
    {"until_y": 0.100, "speed": 0.02, "threshold": 5.0, "contact": 4.0},
    {"until_y": INSERT_STOP_Y, "speed": 0.02, "threshold": 5.0, "contact": 4.0},
]

# ---------------------------------------------------------------------------
# STEPS
# ---------------------------------------------------------------------------
STEPS = [
    {"name": "open gripper",   "gripper": "open"},
    {"name": "above pick",     "pose": ABOVE_PICK},
    {"name": "down to pick",   "pose": PICK, "linear": True},
    {"name": "grab the rod",   "gripper": "close"},
    {"name": "up from pick",   "pose": ABOVE_PICK, "linear": True},

    {"name": "above place",    "pose": ALIGN_HOLE},
    {"name": "insert",         "pose": INSERTED_IN_HOLE, "insert": True,
     "zones": INSERT_ZONES},
    {"name": "release the rod", "gripper": "open"},
    {"name": "up from place",  "pose": ABOVE_HOLE, "linear": True},
    {"name": "home",           "pose": HOME},
]
# ---------------------------------------------------------------------------


if __name__ == "__main__":
    run(STEPS,
        robot_ip=ROBOT_IP, force_stop=FORCE_STOP, threshold=THRESHOLD,
        speed_j=JOINT_SPEED, acc_j=JOINT_ACC,
        speed_l=LINEAR_SPEED, acc_l=LINEAR_ACC,
        pause_s=PAUSE_AFTER_MOVE, gripper_s=GRIPPER_TIME,
        contact_threshold=CONTACT_THRESHOLD,
        search_step_mm=SEARCH_STEP_MM, search_max_mm=SEARCH_MAX_MM,
        search_reset_mm=SEARCH_RESET_MM, search_feed_mm=SEARCH_FEED_MM,
        search_rot_deg=SEARCH_ROT_DEG, stop_distance=INSERT_STOP_DISTANCE)
