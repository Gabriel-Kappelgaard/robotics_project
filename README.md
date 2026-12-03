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

In URSim, open the pendant at <http://localhost:6080/vnc.html>, power the robot
on and release the brakes, then press Enter in the `shell` window.

### By hand

Every terminal is ready to use once the [shell setup](#5-shell-setup) is done.

**Terminal 1: Arduino bridge** (skip without a sensor)
```bash
ros2 launch ur_app_demo arduino_bridge.launch.py port:=/dev/ttyACM0
```

**Terminal 2: waypoints + RViz**
```bash
ros2 launch ur_app_demo waypoints.launch.py robot_ip:=127.0.0.1 threshold:=512
# without a force sensor:
ros2 launch ur_app_demo waypoints.launch.py robot_ip:=127.0.0.1 force_stop:=false
```

---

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

After editing, rebuild (not needed with `colcon build --symlink-install`):
```bash
cd ~/robotics_project
colcon build --packages-select ur_app_demo
source install/setup.bash
```

> Tip: `roll=180, pitch=0, yaw=0` points the tool straight down.

## Force stop

`waypoints` listens on `/arduino_force` (`std_msgs/Int32`, force magnitude in mN from [the Arduino sketch](arduino/force_sensor/force_sensor.ino)). ROS parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `robot_ip` | `192.168.1.254` | Robot or URSim address |
| `force_stop` | `true` | `false` runs without the sensor |
| `threshold` | none | Stop at this value or above (required when `force_stop` is on) |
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
| `imu_calibration --ip <ip> --port <port>` | Records the BNO055 at fixed orientations and accelerations to CSV (see [IMU calibration](#imu-calibration)) |
| `arduino_bridge` | Serial ⇄ ROS: `/arduino_force` (corrected) and `/arduino_force_raw` out, `/gripper_cmd` in |

## IMU calibration

Collects BNO055 data at known orientations and accelerations, for a
calibration certificate. It owns the robot and the serial port, so stop
`arduino_bridge` and `waypoints` first.

1. Flash [`arduino/imu_calibration/imu_calibration.ino`](arduino/imu_calibration/imu_calibration.ino)
   (streams accelerometer, gravity, linear acceleration and calibration status
   at 50 Hz). Flash `force_sensor.ino` back afterwards.
2. Check the orientations and motions at the top of
   [`imu_calibration.py`](src/ur_app_control/ur_app_demo_py/ur_app_demo/imu_calibration.py)
   (wrist-only moves from a tool-down home; check the gripper's clearance when
   the tool points up). Gripper empty.
3. Run:
   ```bash
   ros2 run ur_app_demo imu_calibration --ip 127.0.0.1 --port /dev/ttyACM0
   ```

One CSV row per IMU sample, with a `phase` label (`static:<name>`,
`dyn:<axis>:a<acc>:...`), the robot state at the same moment, and `up_tcp`,
the reference reading of an ideal accelerometer at rest in the TCP frame. The
script prints the mean reading per orientation at the end. The IMU mount
rotation is not assumed; estimate it from the static phases (e.g.
`scipy.spatial.transform.Rotation.align_vectors`). For the dynamic phases,
differentiate `target_tcp_speed` over `robot_t`.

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
                ├── imu_calibration.py  # IMU data at known orientations / accelerations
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
