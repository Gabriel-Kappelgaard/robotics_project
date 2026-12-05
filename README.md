# UR5e Motion over RTDE (ROS 2 Jazzy + ur_rtde)

Move a Universal Robots UR5e through a list of positions using
[ur_rtde](https://sdurobotics.gitlab.io/ur_rtde/), and stop it when a force
sensor on an Arduino crosses a threshold. ROS 2 is used around the robot: the
Arduino bridge, the force topic and RViz.

The robot is commanded directly over RTDE with UR's own `moveJ` / `moveL`.
There is no MoveIt and no `ur_robot_driver`, so there is also **no collision
checking**: check every path yourself before running it.

| | |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| Robot | UR5e (URSim in docker, or the real robot) |
| Motion | ur_rtde |
| Package | `ur_app_demo` (Python) |

> Only one program may control the robot. Don't run `ur_robot_driver`
> (External Control) at the same time as `waypoints` or `rtde_demo`.

---

## Quick start

Do the one-time [setup](#setup) first. Then:

```bash
./start_env.sh ursim --build
```

This opens a tmux session with URSim, RViz, the Arduino bridge and a shell with
the waypoints command already typed. Use `--no-arduino` to run without the
force sensor, and `./start_env.sh real` with `ROBOT_IP=<ip>` for the real robot.

Add `--driver` to run UR's own driver (`ur_robot_driver`) instead of the RTDE
view, for the robot's External Control program to connect to. The `shell`
window prints the host IP to set in External Control (port 50002). While the
driver runs, `waypoints` and `main.py` can't control the robot. For the UR5e:

```bash
ROBOT_IP=192.168.1.254 ./start_env.sh real --driver
```

In URSim, open the pendant at <http://localhost:6080/vnc.html>, power the robot
on and release the brakes, then press Enter in the `shell` window.

Moving around tmux: `Ctrl+b` then `n` / `p` for the next / previous window, or
`Ctrl+b` then the window number. `Ctrl+b` then `d` detaches and leaves
everything running; `tmux attach -t ur` gets you back.

To stop everything (closes all windows and the programs in them):

```bash
tmux kill-session -t ur
```

If the URSim container is still running afterwards (`docker ps`), stop it with
`docker stop ursim`.

Running `start_env.sh` again also kills the old session before starting a new one.

### By hand

Every terminal is ready to use once the [shell setup](#5-shell-setup) is done.

**Terminal 1: Arduino bridge** (skip without a sensor)
```bash
ros2 launch ur_app_demo arduino_bridge.launch.py port:=/dev/ttyACM0
```

**Terminal 2: waypoints + RViz**
```bash
ros2 launch ur_app_demo waypoints.launch.py robot_ip:=127.0.0.1 threshold:=5.0
# without a force sensor:
ros2 launch ur_app_demo waypoints.launch.py robot_ip:=127.0.0.1 force_stop:=false
```

---

## Pick and place: `main.py`

[`main.py`](main.py) runs the whole pick and place. Open it, edit the settings,
positions and the `STEPS` list at the top, and run it from the workspace (no
rebuild needed, also not after editing `waypoints.py`):

```bash
cd ~/robotics_project
python3 main.py
```

Start the Arduino bridge first (Terminal 1 below, or `start_env.sh`). For URSim
without the sensor, set `FORCE_STOP = False` in `main.py`.

```python
STEPS = [
    {"name": "open gripper",  "gripper": "open"},
    {"name": "above pick",    "pose": ABOVE_PICK},
    {"name": "down to pick",  "pose": PICK, "linear": True},
    {"name": "grab the rod",  "gripper": "close"},
    {"name": "wait a bit",    "pause": 2.0},
    ...
]
```

| Step | Does |
|---|---|
| `"pose": [...]` | Move the tool there (joint-space move) |
| `"pose": [...], "linear": True` | Move the tool there in a straight line |
| `"joints": [...]` | Move to joint angles (degrees) |
| `"gripper": "close"` / `"open"` | Publish `1` / `0` on `/gripper_cmd`; the bridge sends `G1` / `G0` to the Arduino, which moves the gripper and switches the mass compensation |
| `"tare": True` | Publish on `/force_tare`; the bridge sends `T` and the Arduino zeroes the force sensor (about 1 s). Use it after the load on the sensor changes (rod lifted, rod released), with the arm still |
| `"pause": 2.0` | Wait, in seconds |

A move can add `"speed"` to override the speed for that step, and `"force_stop": False` to ignore the force thresholds for that move only (used on "up from pick": the rod's weight comes on the sensor before the next tare; a dead sensor still stops it).

**Insert** (for the rod): a `"pose"` step with `"insert": True` pushes the
tool straight along y with a speed command (`speedL`, orientation unchanged)
until it reaches the pose's y; the pose's x and z are where the hole should
be. When the force reaches `CONTACT_THRESHOLD` (below `THRESHOLD`) it stops
and slides in x/z to the next offset of a square spiral around that x/z,
`SEARCH_STEP_MM` apart, up to ±`SEARCH_MAX_MM`. If the force has dropped
after the slide (clear of what it hit) it pushes on, otherwise it tries the
next offset; with no offset left the run stops with a FAULT. A contact
`SEARCH_RESET_MM` further along y than the one that started the search (it
got further into the hole) starts a new search around the x/z it got there
with. A force stop
during an insert backs off 1 mm along y and the search goes on once the force
is low. `"speed"` sets the push speed. ROS parameters: `contact_threshold`,
`search_step_mm`, `search_max_mm`, `search_reset_mm`. The force stop
works as in [Force stop](#force-stop). With the force stop on, a gripper step
waits until `arduino_bridge` is running. `--ros-args -p name:=value` still
overrides any setting, e.g. `python3 main.py --ros-args -p threshold:=6.0`.

`main.py` uses the same code as `ros2 run ur_app_demo waypoints`; the step
types above also work in the `WAYPOINTS` list of `waypoints.py`.

## Editing the waypoints

Open [`src/ur_app_control/ur_app_demo_py/ur_app_demo/waypoints.py`](src/ur_app_control/ur_app_demo_py/ur_app_demo/waypoints.py)
and edit the list at the top:

```python
WAYPOINTS = [
    {"name": "home",    "joints": [0, -90, 90, -90, -90, 0]},
    {"name": "point_A", "pose": [0.40,  0.20, 0.40, 180, 0, 0]},
    {"name": "point_B", "pose": [0.40, -0.20, 0.40, 180, 0, 0], "linear": True},
    {"name": "home",    "joints": [0, -90, 90, -90, -90, 0]},
]
```

Each waypoint uses **one** of two formats:

| Key | Format | Units |
|---|---|---|
| `"pose"` | `[x, y, z, roll, pitch, yaw]` of the TCP, relative to `base_link` | metres, degrees |
| `"joints"` | `[base, shoulder, elbow, wrist1, wrist2, wrist3]` | degrees |

Poses use the ROS `base_link` frame (as in RViz), not the `base` frame shown on
the teach pendant: x and y have the opposite sign there. The TCP is the one set
on the robot; with a zero TCP offset it is `tool0`.

A pose waypoint moves in joint space (`moveJ_IK`). Add `"linear": True` to move
the tool in a straight line (`moveL`). `"name"` is only used in the log output.
All waypoints are checked for reachability before the robot moves.

Settings below the list:

| Setting | Meaning |
|---|---|
| `SPEED_J`, `ACC_J` | Joint moves, rad/s and rad/s² |
| `SPEED_L`, `ACC_L` | Linear moves, m/s and m/s² |
| `DECEL_J`, `DECEL_L` | Braking when the force stop hits |
| `PAUSE_SECONDS` | Pause at each waypoint |
| `GRIPPER_SECONDS` | Wait after a gripper step |

These are also ROS parameters: `speed_j`, `acc_j`, `speed_l`, `acc_l`,
`pause_s`, `gripper_s`.

After editing, rebuild (not needed with `colcon build --symlink-install`):
```bash
cd ~/robotics_project
colcon build --packages-select ur_app_demo
source install/setup.bash
```

> Tip: `roll=180, pitch=0, yaw=0` points the tool straight down.

## Force stop

`waypoints` listens on `/arduino_force` (`std_msgs/Float32`, signed force in N, 2 decimals, from [the Arduino sketch](arduino/force_sensor/force_sensor.ino)). ROS parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `robot_ip` | `192.168.1.254` | Robot or URSim address |
| `force_stop` | `true` | `false` runs without the sensor |
| `threshold` | none | Stop when the force reaches this size, in either direction (required when `force_stop` is on) |
| `hysteresis` | `50` | Value must drop below `threshold - hysteresis` to resume |
| `resume_delay` | `1.0` | Seconds the value must stay low before resuming |
| `stale_s` | `0.5` | Stop if no sensor message arrives for this long |

To compare the corrected force with the raw gauge reading (`start_env.sh` opens
this in the `plot` window):
```bash
ros2 run rqt_plot rqt_plot /arduino_force/data /arduino_force_raw/data
```

After a stop the robot continues to the same waypoint. A protective stop,
emergency stop or lost connection ends the run; restart the node afterwards.

## Other executables

| Executable | What it does |
|---|---|
| `rtde_demo <ip>` | Small smoke test without ROS: nudge base, 5 cm up and back |
| `rtde_joint_states` | Publishes `/joint_states` from RTDE (used by `view_rtde.launch.py`) |
| `arduino_bridge` | Serial ⇄ ROS: `/arduino_force` (corrected) and `/arduino_force_raw` out, `/gripper_cmd` in (sent as `G1`/`G0`), `/force_tare` in (sent as `T`) |

---

## Setup

### 1. Install ROS 2 Jazzy

Follow the [official install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), then:
```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

### 2. Install dependencies
```bash
sudo apt update
sudo apt install \
    ros-jazzy-ur-description \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-rviz2 \
    ros-jazzy-rmw-cyclonedds-cpp \
    python3-scipy \
    python3-serial \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep \
    tmux
```

ur_rtde has no apt/rosdep package for Python, so install it with pip into the
system Python that ROS uses:
```bash
pip install --user --break-system-packages ur_rtde
```

### 3. URSim (simulator)
```bash
docker run -d --name ursim --net=host universalrobots/ursim_e-series
```
After that, `docker start ursim` (or `start_env.sh`) starts it again.

### 4. Clone and build
```bash
git clone https://github.com/Gabriel-Kappelgaard/robotics_project.git ~/robotics_project
cd ~/robotics_project
rosdep install --from-paths src --ignore-src -r -y
colcon build
```

### 5. Shell setup

Add the workspace and the DDS settings to `~/.bashrc`, so every new terminal
(including the tmux windows from `start_env.sh`) has them:
```bash
cat >> ~/.bashrc <<'EOF'
source ~/robotics_project/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/robotics_project/cyclonedds.xml
EOF
```
Then open a new terminal.

| Line | Why |
|---|---|
| `source .../install/setup.bash` | Adds this workspace's packages (`ur_app_demo`, ...) on top of ROS |
| `RMW_IMPLEMENTATION` | Every node uses Cyclone DDS |
| `CYCLONEDDS_URI` | Uses [`cyclonedds.xml`](cyclonedds.xml), which keeps discovery on this machine (loopback) |

Without the last two, nodes in different terminals can't see each other's
topics. If `ros2 topic list` misses topics that `ros2 topic list --no-daemon`
shows, run `ros2 daemon stop` once.

### Real robot

On the pendant, enable **Remote Control** (Settings → System → Remote Control)
and switch the robot to remote mode, otherwise ur_rtde can't upload its control
script.

---

## Repository layout

```text
robotics_project/
├── main.py                             # pick and place (edit here, python3 main.py)
├── start_env.sh                        # tmux: URSim, RViz, bridge, shell
├── cyclonedds.xml                      # Cyclone DDS: loopback-only discovery
└── src/
    ├── ur_app_bringup/                 # (empty CMake package, for later bringup files)
    └── ur_app_control/
        └── ur_app_demo_py/             # ROS package "ur_app_demo"
            ├── setup.py                # registers the executables
            ├── package.xml
            ├── launch/
            │   ├── waypoints.launch.py
            │   ├── view_rtde.launch.py
            │   └── arduino_bridge.launch.py
            └── ur_app_demo/
                ├── waypoints.py        # move through a list of poses (edit here)
                ├── rtde_demo.py
                ├── rtde_joint_states.py
                └── arduino_bridge.py
```

To add another script, put it in `ur_app_demo/` with a `main()` function and add a
line to `console_scripts` in `setup.py`.

## Troubleshooting

| Problem | Fix |
|---|---|
| `No module named rtde_control` | Install ur_rtde (Setup step 2). |
| Pendant says "no controller" / can't power on | URSim's controller exits if ports 30001-30004 are taken. On WSL with mirrored networking, Windows programs (e.g. PyCharm) can hold them. `start_env.sh` checks this and names the program; close it and run the script again. |
| Connection refused / timeout | Check `robot_ip`, that URSim is running, and (real robot) Remote Control mode. |
| `waypoint ... is not reachable` | The pose is out of reach or outside the safety limits. Move it closer to the base or change the orientation. |
| `FAULT: ... control script not running` | Robot not powered on / brakes not released, or a protective stop. Clear it on the pendant and restart the node. |
| Waits forever at start | `force_stop` is on and no `/arduino_force` value below `threshold - hysteresis` has arrived. Check the bridge or use `force_stop:=false`. |
| Nodes don't see each other's topics | Every terminal needs the same `RMW_IMPLEMENTATION` and `CYCLONEDDS_URI` (see [Shell setup](#5-shell-setup)). Then `ros2 daemon stop`. |
| `No executable found` | Rebuild and `source install/setup.bash`. Check `ros2 pkg executables ur_app_demo`. |

## References

- [ur_rtde docs](https://sdurobotics.gitlab.io/ur_rtde/)
- [URSim docker image](https://hub.docker.com/r/universalrobots/ursim_e-series)
- [ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/)
- [ur_description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)
