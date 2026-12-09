#!/usr/bin/env python3
"""
Pick rods from a holder and push them through holes in a fin stack (UR3e).

Run from the repository folder, with arduino_bridge running:
    python3 main.py              # log folder runs/<date-time>_run
    python3 main.py my_test      # log folder runs/<date-time>_my_test
Override a setting without editing the file:
    python3 main.py --ros-args -p robot_ip:=127.0.0.1 -p force_stop:=false

Edit the settings, positions and rod_steps() below; no rebuild needed.
The step types are described at the top of
src/ur_app_control/ur_app_demo_py/ur_app_demo/waypoints.py.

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
ROBOT_IP = "192.168.1.254"  # real robot; URSim: 127.0.0.1
FORCE_STOP = True           # False: run without the force sensor (URSim only)
THRESHOLD = 5.0             # N, normal moves stop at this force

JOINT_SPEED, JOINT_ACC = 2.0, 2.0     # rad/s, rad/s^2   moves without "linear"
LINEAR_SPEED, LINEAR_ACC = 1.0, 1.2   # m/s, m/s^2       straight-line moves
PAUSE_AFTER_MOVE = 0.05     # s, short stop after every move
RESUME_DELAY = 0.3          # s, a move (re)starts once the force was low this long
GRIPPER_TIME = 0.3          # s, wait for the gripper to open or close

# Hole search during an insert (see waypoints.py, "insert")
SEARCH_RESET_MM = 0.3       # a contact this much further in starts a new search
SEARCH_FEED_MM = 0.25       # push this much further in during each slide
SEARCH_ROT_DEG = 0.5        # turn the last joint +- this on alternate slides

LOG_DIR = Path(__file__).parent / "runs"   # plot: python3 tools/plot_cycle.py runs/*

# ---------------------------------------------------------------------------
# POSITIONS   [x, y, z, roll, pitch, yaw]   metres, degrees, ROS base_link
# (as in RViz; x and y have the opposite sign on the teach pendant).
# roll=-180, pitch=0, yaw=0 points the tool straight down.
# These are positions of rod 1 / hole 1; the others are shifted by the pitches.
# ---------------------------------------------------------------------------
HOME = [-0.342, 0.247, 0.200, -180, 0, 0]

ABOVE_PICK = [-0.342, 0.247, 0.160, -180, 0, 0]
PICK = [-0.342, 0.247, 0.132, -180, 0, 0]

INSERT_STOP_Y = 0.053       # y where the rod sticks out 25 mm past the hole
FINAL_STOP_Y = 0.046        # y for the last push (fingers on the rod's back end)
ALIGN_HOLE = [-0.369, 0.100, 0.1767, -180, 0, -90]   # in front of the hole
INSERTED = [-0.369, INSERT_STOP_Y, 0.1767, -180, 0, -90]
ABOVE_HOLE = [-0.369, INSERT_STOP_Y, 0.220, -180, 0, -90]

RODS = [0, 1, 2]            # which rods to do, 0-based, e.g. [1] = only the 2nd
ROD_PITCH_Y = 0.025         # m, rod i is picked at PICK + i * ROD_PITCH_Y in y
HOLE_PITCH_X = -0.0185      # m, hole i is at ALIGN_HOLE + i * HOLE_PITCH_X in x

# ---------------------------------------------------------------------------
# INSERT ZONES: push speed and force limits by how far in the rod is.
# A zone applies until the TCP passes its until_y; past the last one, the
# last zone applies. until_y m, speed m/s, threshold / contact N,
# search_step_mm / search_max_mm: hole-search grid. "in_hole": the rod is
# already in the hole (search keeps its centre and presses gently).
# Tuning history: docs/S4_regrip, docs/Y1_full_cycle, docs/Y2_cycle_time.
# ---------------------------------------------------------------------------
FACE_Y = 0.086              # TCP y where the rod tip touches the fin stack
INSERT_ZONES = [
    {"until_y": FACE_Y + 0.005, "speed": 0.02, "threshold": 5.0, "contact": 4.0,     # free approach
     "search_step_mm": 0.25, "search_max_mm": 1.0},
    {"until_y": FACE_Y - 0.016, "speed": 0.003, "threshold": 5.0, "contact": 2.0,    # slow: touch the face, find the hole
     "search_step_mm": 0.25, "search_max_mm": 1.0},
    {"until_y": INSERT_STOP_Y, "speed": 0.01, "threshold": 5.5, "contact": 4.0,      # in the hole
     "search_step_mm": 0.25, "search_max_mm": 0.5, "in_hole": True},
]
# Regrip, rod already in the hole: no slow face zone.
SHORT_REGRIP_ZONES = [INSERT_ZONES[-1]]
# Regrip, rod already through: more friction, so higher limits and faster.
LONG_REGRIP_ZONES = [
    {"until_y": INSERT_STOP_Y, "speed": 0.045, "threshold": 10.0, "contact": 8.0,
     "search_step_mm": 0.25, "search_max_mm": 0.5, "in_hole": True},
]

# After the first insert the gripper lets go, slides back along the rod and
# pushes again (docs/S4_regrip). One entry per regrip: how far back (m, +y)
# and the zones for its push. The last one is the final push: the closed
# fingers push the rod's back end to FINAL_STOP_Y.
REGRIPS = [
    (0.020, SHORT_REGRIP_ZONES),
    (0.035, SHORT_REGRIP_ZONES),
    (0.100, LONG_REGRIP_ZONES),
    (0.100, LONG_REGRIP_ZONES),
    (0.100, LONG_REGRIP_ZONES),
]


# ---------------------------------------------------------------------------
# STEPS
# ---------------------------------------------------------------------------
def shifted(pose, dx=0.0, dy=0.0):
    return [pose[0] + dx, pose[1] + dy, *pose[2:]]


def regrip_steps(k, back, zones, inserted, final):
    goal = shifted(inserted, dy=FINAL_STOP_Y - INSERT_STOP_Y) if final else inserted
    return [
        {"name": f"regrip {k}: back",    "pose": shifted(inserted, dy=back), "linear": True},
        {"name": f"regrip {k}: grab",    "gripper": "close"},
        {"name": f"regrip {k}: insert",  "pose": goal, "insert": True, "zones": zones},
        {"name": f"regrip {k}: release", "gripper": "open"},
    ]


def rod_steps(i):
    """All steps for rod i (0-based): pick, insert, regrips, back home."""
    above_pick = shifted(ABOVE_PICK, dy=i * ROD_PITCH_Y)
    pick = shifted(PICK, dy=i * ROD_PITCH_Y)
    align = shifted(ALIGN_HOLE, dx=i * HOLE_PITCH_X)
    inserted = shifted(INSERTED, dx=i * HOLE_PITCH_X)
    above_hole = shifted(ABOVE_HOLE, dx=i * HOLE_PITCH_X)
    steps = [
        {"name": "open gripper",    "gripper": "open"},
        {"name": "above pick",      "pose": above_pick},
        {"name": "down to pick",    "pose": pick, "linear": True},
        {"name": "grab the rod",    "gripper": "close"},
        {"name": "up from pick",    "pose": above_pick, "linear": True},
        {"name": "in front of hole", "pose": align},
        {"name": "insert",          "pose": inserted, "insert": True, "zones": INSERT_ZONES},
        {"name": "release the rod", "gripper": "open"},
    ]
    for k, (back, zones) in enumerate(REGRIPS, 1):
        steps += regrip_steps(k, back, zones, inserted, final=k == len(REGRIPS))
    steps += [
        {"name": "up from hole",    "pose": above_hole, "linear": True},
        {"name": "home",            "pose": HOME},
    ]
    return [{**s, "name": f"rod {i + 1}: {s['name']}"} for s in steps]


STEPS = [step for i in RODS for step in rod_steps(i)]


if __name__ == "__main__":
    args = remove_ros_args(sys.argv)   # --ros-args ... is not the label
    run(STEPS,
        robot_ip=ROBOT_IP, force_stop=FORCE_STOP, threshold=THRESHOLD,
        speed_j=JOINT_SPEED, acc_j=JOINT_ACC,
        speed_l=LINEAR_SPEED, acc_l=LINEAR_ACC,
        pause_s=PAUSE_AFTER_MOVE, gripper_s=GRIPPER_TIME, resume_delay=RESUME_DELAY,
        search_reset_mm=SEARCH_RESET_MM, search_feed_mm=SEARCH_FEED_MM,
        search_rot_deg=SEARCH_ROT_DEG,
        log_dir=str(LOG_DIR), log_label=args[1] if len(args) > 1 else "run")
