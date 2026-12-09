#!/usr/bin/env python3
"""
Pick and place with the UR3e.

Run (from ~/robotics_project, with arduino_bridge running):
    python3 main.py              # log folder <date-time>_run
    python3 main.py push_test    # log folder <date-time>_push_test

Each run is logged to LOG_DIR (docs/Y1_full_cycle); plot with
    python3 tools/plot_cycle.py docs/Y1_full_cycle/data/*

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
        around where it got to (inside the hole, i.e. zones with their own
        search grid: around the same centre)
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
from rclpy.utilities import remove_ros_args  # noqa: E402


# ---------------------------------------------------------------------------
# SETTINGS
# ---------------------------------------------------------------------------
ROBOT_IP = "192.168.1.254" # URSim: 127.0.0.1, real robot: its IP address "192.168.1.254"
FORCE_STOP = True          # False: run without the force sensor (URSim)
THRESHOLD = 5.0             # N, stop at this force or above
CONTACT_THRESHOLD = 4.0     # N, insert: contact, search (must be below THRESHOLD)
SEARCH_STEP_MM = 0.25       # insert: x/z step between search offsets
SEARCH_MAX_MM = 1.0        # insert: search up to this far from the hole's x/z
SEARCH_RESET_MM = 0.3      # insert: this much further in, start a new search (Y2: 1.0 -> 0.3, fin edges ~1 mm apart reused one search)
SEARCH_FEED_MM = 0.25      # insert: push this much further in during each slide
SEARCH_ROT_DEG = 0.5       # insert: turn the last joint +-this on alternate slides (Y2: 0 and 0.25 jammed; 0.5 freed a 6 N jam)
# Inside the hole the rod can't slide 1 mm sideways: finer search there
# (zones "in the hole" and REGRIP_ZONES).
SEARCH_IN_STEP_MM = 0.25     # insert: x/z step for searches inside the hole
SEARCH_IN_MAX_MM = 0.5      # insert: up to this far, inside the hole
# Insert stops at INSERT_STOP_Y (robot, precise) or when the distance sensor
# reads INSERT_STOP_DISTANCE or less, whichever first (docs/C5_distance_sensor).
# Both = the rod sticks out 25 mm. Teach: put the rod at 25 mm by hand, read
# y on the pendant / RViz and `ros2 topic echo /arduino_distance`.
# Sensor fit valid >= ~0.070 m. -1 = sensor stop off.
# Off (Y1): below 70 mm the reading barely follows y (~30 mm at y 0.058-0.069)
# -> it ended 31/32 pushes 5-16 mm early. Robot y only until S2 (Kalman).
INSERT_STOP_Y = 0.053        # m, base_link y; C5 set 2, 25 mm point (UR y -0.05304)
INSERT_STOP_DISTANCE = -1    # m, /arduino_distance at the same point (taught 0.031, 178.8 us)

JOINT_SPEED = 2.0          # rad/s     moves without "linear"
JOINT_ACC = 2.0            # rad/s^2 (Y2: 1.0 -> 2.0)
LINEAR_SPEED = 1.0        # m/s       straight-line moves
LINEAR_ACC = 1.2          # m/s^2 (Y2: 0.6 -> 1.2)
PAUSE_AFTER_MOVE = 0.05    # s, short stop after every move (Y2: 0.1 -> 0.05)
RESUME_DELAY = 0.3         # s, a move starts once the force was low this long (Y2: 1.0 -> 0.3; ~0.8 s waits after a pressed push)
GRIPPER_TIME = 0.3         # s, wait for the gripper to open or close (Y2: 1.0 -> 0.3, user)
LOG_DIR = Path(__file__).parent / "docs/Y1_full_cycle/data"   # "" = no run log

# ---------------------------------------------------------------------------
# POSITIONS   [x, y, z, roll, pitch, yaw]   metres, degrees
# roll=180, pitch=0, yaw=0 points the tool straight down.
# ---------------------------------------------------------------------------
HOME = [-0.342, 0.247, 0.200, -180, 0, 0.0]            # joint angles, degrees

ABOVE_PICK = [-0.342, 0.247, 0.160, -180, 0, 0.0]
PICK = [-0.342, 0.247, 0.132, -180, 0, 0.0]

ALIGN_HOLE = [-0.369, 0.100, 0.1767, -180.0, -0.0, -90.0]
INSERTED_IN_HOLE = [-0.369, INSERT_STOP_Y, 0.1767, -180.0, -0.0, -90.0]

ABOVE_HOLE = [-0.369, INSERT_STOP_Y, 0.220, -180.0, -0.0, -90.0]   # z 0.241 -> 0.220 (Y3: rod 3 hole out of reach higher, user)

# Regrip (docs/S4_regrip): at the stop, open, slide back along the rod by
# the next REGRIP_BACKS value (open fingers around the rod), close and push
# again. First ones short: the rod sags until it is through the hole.
# A push whose force stays below EMPTY_BELOW over its first EMPTY_AFTER_MM
# closed on nothing (behind the rod end): it becomes the final push, the
# closed fingers push the rod's back end to FINAL_STOP_Y / FINAL_STOP_DISTANCE
# (25 mm sticking out at the back), and the remaining regrips are skipped.
REGRIP_BACKS = [0.020, 0.035] + [0.100] * 6   # m, along +y (away from the hole)
EMPTY_AFTER_MM = 25         # mm of push to judge "empty" over
EMPTY_BELOW = 0.5           # N, gripped pushes read >= 1.04 N, empty 0.06 N (Y1)
# Taught: rod by hand 25 mm out at the back, gripper closed, fingers on
# the rod end; y (pendant / RViz) and /arduino_distance.
FINAL_STOP_Y = 0.046           # m, base_link y (taught 0.031, +15 mm further out, user)
FINAL_STOP_DISTANCE = -1       # m, /arduino_distance (taught 0.020 +15 mm = 0.035); off, see INSERT_STOP_DISTANCE

# Insert speed and force limits by depth, in push order (y goes from
# ALIGN_HOLE's 0.100 down to INSERTED_IN_HOLE's 0.053). A zone applies until
# the TCP passes its until_y; past the last one, the last zone applies.
#   until_y: m (base_link y)   speed: m/s   threshold, contact: N
# Tuned in S4 (docs/S4_regrip); margins vs measured peaks: docs/Y1_full_cycle.
# Slow "face" zone around FACE_Y (y where the rod tip touches the hole face):
# soft first touch, so the search slides with a light press.
# FACE_Y = TCP y when the tip touches the face: logged first contacts
# 85.0-86.7 mm in 8/11 runs, 66.5 / 72.0 once each (docs/Y1_full_cycle).
# Slow zone 0.091 -> 0.070: starts just before the cluster, still covers 72.
FACE_Y = 0.086              # m, measured (Y1)
FACE_BEFORE = 0.005         # m, slow zone starts this far before FACE_Y
FACE_AFTER = 0.016          # m, and ends this far past it
INSERT_ZONES = [
    {"until_y": FACE_Y + FACE_BEFORE, "speed": 0.02, "threshold": 5.0, "contact": 4.0},   # free approach
    {"until_y": FACE_Y - FACE_AFTER, "speed": 0.003, "threshold": 5.0, "contact": 2.0},   # face + entry
    # in the hole: steady push friction up to 2.8 N (Y1), 3.5 N (Y2 20:41)
    # -> 4 / 5.5 N (was 3 / 4). 5 / 6.5 tried (Y2 20:47): force jumped past
    # the contact straight to the threshold (no contact search) -> reverted.
    # 10 mm/s (was 20): force jumped ~4 N in one 10 Hz sample at y 63-66 (Y2);
    # 5 mm/s: softer hit on each fin edge (the hole is a stack of fins, Y2);
    # 7.5 mm/s: 5 worked (1-2 slides per fin), a bit faster (user); 10 mm/s (user)
    {"until_y": INSERT_STOP_Y, "speed": 0.01, "threshold": 5.5, "contact": 4.0,         # in the hole
     "search_step_mm": SEARCH_IN_STEP_MM, "search_max_mm": SEARCH_IN_MAX_MM},
]
# The long (REGRIP_LONG) regrips: rod already sticks out on the far side ->
# one zone, no slow face zone, higher limits. Short regrips: SHORT_REGRIP_ZONES.
REGRIP_LONG = 0.100         # m, regrips this long or longer use REGRIP_ZONES
# Short regrips: rod already in the hole -> no slow face zone (soft first
# touch not needed; its 3 mm/s and friction "contacts" cost ~25 s, Y1):
# one zone with the "in the hole" settings and the fine search grid.
SHORT_REGRIP_ZONES = [{**INSERT_ZONES[-1], "until_y": INSERT_STOP_Y}]
# Long regrips: steady push friction 5-6 N (Y1, rises as the rod gets
# through) -> 8 / 10 N (was 6 / 8): friction no longer starts searches.
# 45 mm/s (was 30, Y2): rod through both sides, contacts there are friction.
REGRIP_ZONES = [
    {"until_y": INSERT_STOP_Y, "speed": 0.045, "threshold": 10.0, "contact": 8.0,
     "search_step_mm": SEARCH_IN_STEP_MM, "search_max_mm": SEARCH_IN_MAX_MM},
]

# ---------------------------------------------------------------------------
# STEPS
# ---------------------------------------------------------------------------
# --- Y3: multiple rods (docs/Y3_multiple_rods) ------------------------------
# Rod i is picked at PICK + i * ROD_PITCH_Y (rods side by side in y, going
# away from the fin stack) and inserted into the hole at ALIGN_HOLE +
# i * HOLE_PITCH_X (holes in a row along x, going away from the robot base).
# Each rod runs the single-rod sequence above (pick, insert, regrips, final
# push) and ends at HOME. RODS: which rods to do, e.g. [1] = only the 2nd.
RODS = [0, 1, 2]
ROD_PITCH_Y = 0.025         # m, next rod +y (away from the fin stack)
HOLE_PITCH_X = -0.0185      # m, next hole -x in base_link (away from the robot base); 20 -> 17.5 (measured) -> 18 -> 18.5 (hole 3 aimed too close to the base, user)
# Rod end by count, not force (Y3): gripped pushes late in the rod read
# 0.07-0.40 N, same as empty (0.07-0.21 N) -> EMPTY_BELOW fired 1-2 regrips
# early. Same rod length every time: the real empty was regrip 5 in 3/3 runs.
# Regrip FINAL_REGRIP is always the final push; earlier ones always push.
FINAL_REGRIP = 5


def shifted(pose, dx=0.0, dy=0.0):
    return [pose[0] + dx, pose[1] + dy, *pose[2:]]


def rod_steps(i):
    """The single-rod sequence for rod i (0-based), step names "rod <i+1>: ..."."""
    above_pick = shifted(ABOVE_PICK, dy=i * ROD_PITCH_Y)
    pick = shifted(PICK, dy=i * ROD_PITCH_Y)
    align = shifted(ALIGN_HOLE, dx=i * HOLE_PITCH_X)
    inserted = shifted(INSERTED_IN_HOLE, dx=i * HOLE_PITCH_X)
    above_hole = shifted(ABOVE_HOLE, dx=i * HOLE_PITCH_X)
    steps = [
        {"name": "open gripper",   "gripper": "open"},
        {"name": "above pick",     "pose": above_pick},
        {"name": "down to pick",   "pose": pick, "linear": True},
        {"name": "grab the rod",   "gripper": "close"},
        {"name": "up from pick",   "pose": above_pick, "linear": True},

        {"name": "above place",    "pose": align},
        {"name": "insert",         "pose": inserted, "insert": True,
         "zones": INSERT_ZONES},
        {"name": "release the rod", "gripper": "open"},

        *[{**step, "unless_empty": True}
          for k, back in enumerate(REGRIP_BACKS[:FINAL_REGRIP], 1) for step in (
            {"name": f"regrip {k}: back", "linear": True,
             "pose": shifted(inserted, dy=back)},
            {"name": f"regrip {k}: grab",   "gripper": "close"},
            {"name": f"regrip {k}: insert", "pose": inserted, "insert": True,
             "zones": REGRIP_ZONES if back >= REGRIP_LONG else SHORT_REGRIP_ZONES,
             # fixed count: "below" 0 = never empty, 1000 N = always empty
             "empty_check": {"after_mm": EMPTY_AFTER_MM,
                             "below": 1000.0 if k == FINAL_REGRIP else 0.0,
                             "goal_y": FINAL_STOP_Y, "stop_distance": FINAL_STOP_DISTANCE}},
            {"name": f"regrip {k}: release", "gripper": "open"},
        )],
        {"name": "release",        "gripper": "open"},

        {"name": "up from place",  "pose": above_hole, "linear": True},
        {"name": "home",           "pose": HOME},
    ]
    return [{**s, "name": f"rod {i + 1}: {s['name']}"} for s in steps]


STEPS = [step for i in RODS for step in rod_steps(i)]
# --- end Y3 -------------------------------------------------------------------
# ---------------------------------------------------------------------------


if __name__ == "__main__":
    args = remove_ros_args(sys.argv)   # --ros-args ... is not the label
    run(STEPS,
        robot_ip=ROBOT_IP, force_stop=FORCE_STOP, threshold=THRESHOLD,
        speed_j=JOINT_SPEED, acc_j=JOINT_ACC,
        speed_l=LINEAR_SPEED, acc_l=LINEAR_ACC,
        pause_s=PAUSE_AFTER_MOVE, gripper_s=GRIPPER_TIME, resume_delay=RESUME_DELAY,
        contact_threshold=CONTACT_THRESHOLD,
        search_step_mm=SEARCH_STEP_MM, search_max_mm=SEARCH_MAX_MM,
        search_reset_mm=SEARCH_RESET_MM, search_feed_mm=SEARCH_FEED_MM,
        search_rot_deg=SEARCH_ROT_DEG, stop_distance=INSERT_STOP_DISTANCE,
        log_dir=str(LOG_DIR), log_label=args[1] if len(args) > 1 else "run")
