# UR3e rod insertion (ROS 2 Jazzy + ur_rtde)

A UR3e picks rods from a holder and pushes them through holes in a fin stack.
A strain gauge on the gripper measures the push force: on contact the robot
searches sideways for the hole, and it stops if the force gets too high.

```text
 PC (Ubuntu 24.04, or WSL2 on Windows)
 ├── Ethernet ── UR3e          main.py moves it over RTDE (ur_rtde)
 └── USB ─────── Arduino Uno   strain gauge (HX711), IMU (BNO055),
                               gripper servo, distance sensor (HC-SR04)

 arduino_bridge (ROS 2 node):  Arduino serial  ⇄  /arduino_force, /gripper_cmd, ...
 main.py:                      robot + topics  →  pick, insert, regrip, repeat
```

The robot is driven directly with UR's `moveJ` / `moveL` / `speedL` through
ur_rtde. There is no MoveIt and no `ur_robot_driver`, so there is **no
collision checking**: check every path yourself, and keep a hand on the
emergency stop.

| | |
|---|---|
| OS | Ubuntu 24.04 (native or WSL2) |
| ROS 2 | Jazzy, Cyclone DDS |
| Robot | UR3e (or URSim in Docker) |
| Robot IP | `192.168.1.254` |

**Contents:** [Setup](#1-setup-once) ·
[Arduino](#2-arduino) · [Robot](#3-robot) ·
[Test, step by step](#4-test-step-by-step) ·
[Changing the program](#5-changing-the-program) ·
[start_env.sh](#6-start_envsh) · [Reference](#7-reference) ·
[Troubleshooting](#8-troubleshooting)

---

## 1. Setup (once)

### 1.1 ROS 2 Jazzy

Follow the [official install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), then:
```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

### 1.2 Packages

```bash
sudo apt update
sudo apt install \
    ros-jazzy-ur-description ros-jazzy-xacro ros-jazzy-robot-state-publisher \
    ros-jazzy-rviz2 ros-jazzy-rqt-plot ros-jazzy-rmw-cyclonedds-cpp \
    python3-scipy python3-serial python3-pip \
    python3-colcon-common-extensions python3-rosdep tmux
```

ur_rtde has no apt package for Python. Install it with pip into the system
Python that ROS uses:
```bash
pip install --user --break-system-packages ur_rtde
```

### 1.3 URSim (the robot simulator)

Needs [Docker](https://docs.docker.com/engine/install/ubuntu/). Create the
container once:
```bash
docker run -d --name ursim --net=host -e ROBOT_MODEL=UR3 universalrobots/ursim_e-series
```
(`UR3` in this image is the UR3e; the default is a UR5e.) `start_env.sh`
starts it again later.

### 1.4 Clone and build

```bash
git clone https://github.com/Gabriel-Kappelgaard/robotics_project.git ~/robotics_project
cd ~/robotics_project
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

### 1.5 Shell setup

Every terminal needs the workspace and the DDS settings. Add them to `~/.bashrc`:
```bash
cat >> ~/.bashrc <<'EOF'
source ~/robotics_project/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/robotics_project/cyclonedds.xml
EOF
```
Open a new terminal afterwards. [`cyclonedds.xml`](cyclonedds.xml) keeps ROS
discovery on this machine. Without these lines nodes in different terminals
can't see each other's topics.

### 1.6 WSL2 only

- **Networking:** use mirrored networking, so WSL shares the PC's Ethernet
  port with the robot. In `%UserProfile%\.wslconfig` on Windows:
  ```ini
  [wsl2]
  networkingMode=mirrored
  ```
  then `wsl --shutdown` and open WSL again.
- **Arduino USB:** WSL doesn't see USB devices by itself. Install
  [usbipd-win](https://learn.microsoft.com/windows/wsl/connect-usb) on
  Windows, then in an admin PowerShell:
  ```powershell
  usbipd list                      # find the Arduino's BUSID, e.g. 2-3
  usbipd bind --busid 2-3          # once
  usbipd attach --wsl --busid 2-3  # after every replug / reboot
  ```
  In WSL it shows up as `/dev/ttyACM0` (`ls /dev/ttyACM*`). While it is
  attached, the Arduino IDE on Windows can't use it: `usbipd detach --busid 2-3`
  to upload a sketch from Windows.

### 1.7 Serial port permission

```bash
sudo usermod -aG dialout $USER
```
Log out and in again (WSL: `wsl --shutdown`).

---

## 2. Arduino

The Uno runs [`arduino/force_sensor/force_sensor.ino`](arduino/force_sensor/force_sensor.ino).
It streams the force, the accelerometer and the distance over USB (115200 baud)
and moves the gripper on `G1` (close) / `G0` (open).

### Wiring

| Part | Arduino pin |
|---|---|
| HX711 (strain gauge amplifier) DOUT / SCK | D2 / D3 |
| BNO055 IMU SDA / SCL (I²C, address 0x28) | A4 / A5 |
| Gripper servo signal | D9 |
| HC-SR04 Trig / Echo | D7 / D5 |
| HX711, BNO055, HC-SR04 VCC / GND | 5V / GND |
| Gripper servo + / − | **External power supply**, not the Arduino (below) |

> **Important: power the servo from an external power supply.** Connect the
> servo's + and − to a separate supply at the servo's rated voltage (check its
> datasheet), and connect the supply's − to an Arduino GND as well (common
> ground, otherwise the signal on D9 doesn't work). Only the signal wire goes
> to D9. Don't power the servo from the Arduino's 5V pin: when it grips, the
> current draw can drop the voltage and reset the Arduino or disturb the force
> readings.

The BNO055's +y axis must point along the strain gauge axis.

### Upload

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Library Manager: install **Adafruit BNO055** (also installs Adafruit Unified
   Sensor) and **HX711 Arduino Library** by Bogdan Necula. `Servo` is built in.
3. Open `force_sensor.ino`, board **Arduino Uno**, upload.
4. Close the Serial Monitor: only one program can hold the port, and that has
   to be `arduino_bridge`.

The calibration constants at the top of the sketch (`F_CAL_FACTOR`,
`F_OFFSET`, gripper angles) belong to this gauge and gripper. If a part is
swapped, redo them: [C1 force units](docs/C1_force_units/README.md),
[C6 zero](docs/C6_remove_tare/README.md). The masses used for the inertia
correction are parameters of `arduino_bridge`
([C3](docs/C3_gripper_mass/README.md)).

Small test sketches: [`gripper_test.ino`](arduino/gripper_test/gripper_test.ino)
(find the servo's open/close angles) and
[`distance_test.ino`](arduino/distance_test/distance_test.ino) (check the
HC-SR04 wiring).

---

## 3. Robot

1. **Network:** connect the PC to the robot with an Ethernet cable (or the
   same switch).
   - Robot's IP: on the pendant, Settings → System → Network (ours is
     `192.168.1.254`). If it differs, use it as `ROBOT_IP` / `robot_ip`.
   - Your PC's IP on that network: `ip route get 192.168.1.254` (the address
     after `src`). It must be on the same subnet as the robot (e.g.
     `192.168.1.x`).
   - Check the connection: `ping 192.168.1.254`.
2. **Remote control:** on the pendant, enable Settings → System → Remote
   Control, then switch the robot to *Remote* (top right). Otherwise ur_rtde
   can't upload its control script.
3. **TCP:** the positions in `main.py` were taught with the TCP that is set on
   the pendant (about 175 mm along tool z, [C4](docs/C4_tcp/README.md)). If the
   TCP on the pendant is changed, all positions move.
4. Power the robot on and release the brakes.

Only one program may control the robot at a time. Don't run `ur_robot_driver`
(External Control on the pendant) together with `main.py`.

---

## 4. Test, step by step

Go through these in order. Each step tests one more part.

### Step 1: everything in URSim (no robot, no Arduino)

```bash
cd ~/robotics_project
./start_env.sh ursim --build --no-arduino
```

A tmux session opens with URSim, RViz and a `shell` window. In the shell, the
command `python3 .../main.py --ros-args -p robot_ip:=127.0.0.1 -p force_stop:=false`
is already typed.

1. Open the pendant at <http://localhost:6080/vnc.html>, power the robot on
   and release the brakes.
2. Press Enter in the `shell` window. The robot in RViz should do the whole
   pick-and-insert cycle. Gripper steps are skipped (no Arduino), and inserts
   just push straight in (no force, so no search).
3. It should end with `all steps completed`.

Stop everything with `tmux kill-session -t ur` (see [start_env.sh](#6-start_envsh)).

### Step 2: robot connection

Clear the area around the robot. This moves the base 0.2 rad, the tool 5 cm
up and back, and returns (press Enter when it asks):
```bash
ros2 run ur_app_demo rtde_demo 192.168.1.254
```
If it fails, see [Troubleshooting](#8-troubleshooting).

### Step 3: Arduino

With the Arduino plugged in:
```bash
ros2 launch ur_app_demo arduino_bridge.launch.py port:=/dev/ttyACM0
```
In a second terminal:
```bash
ros2 topic echo /arduino_force                                 # N, about 0 at rest
ros2 topic pub --once /gripper_cmd std_msgs/msg/Int32 "{data: 1}"   # close gripper
ros2 topic pub --once /gripper_cmd std_msgs/msg/Int32 "{data: 0}"   # open gripper
```
Push on the gripper along the gauge axis: `/arduino_force` should rise.
Ctrl+C the bridge before the next step.

### Step 4: one rod on the real robot

1. Put the rods in the holder and check the fin stack is in place.
2. In [`main.py`](main.py) set `RODS = [0]` (only the first rod).
3. Start everything:
   ```bash
   ROBOT_IP=192.168.1.254 ./start_env.sh real
   ```
   Windows: `shell` (command typed), `view` (RViz), `bridge` (Arduino bridge +
   live force), `plot` (force graph).
4. Hand on the emergency stop, press Enter in the `shell` window.

### Step 5: all rods

Set `RODS = [0, 1, 2]` and run again (in the `shell` window: arrow up, Enter).

### Logs

Every run of `main.py` writes `runs/<date-time>_<label>/` with `ticks.csv`
(robot pose, forces, state every 20 ms), `events.csv` (the log lines) and
`meta.json` (settings and steps). Give a label with `python3 main.py my_label`.
Plot:
```bash
python3 tools/plot_cycle.py runs/*
```
This writes a `cycle.png` (force vs. depth for each insert) in each run folder
and a `summary.csv` next to them. `runs/` is not committed; copy runs worth
keeping to `docs/<topic>/data/`.

---

## 5. Changing the program

All settings, positions and the step sequence are at the top of
[`main.py`](main.py). Edit and run again; no rebuild needed.

### Positions

`[x, y, z, roll, pitch, yaw]` in metres and degrees, in the ROS `base_link`
frame (as in RViz). **The teach pendant's base frame has x and y with the
opposite sign**: to teach a position, move the robot there on the pendant
(Move tab, base frame), read X, Y, Z, and flip the sign of X and Y.
`roll=-180, pitch=0, yaw=0` points the tool straight down.

`PICK` / `ALIGN_HOLE` / ... are for rod 1 and hole 1. The other rods and holes
are shifted by `ROD_PITCH_Y` and `HOLE_PITCH_X`.

### Steps

`rod_steps(i)` returns the steps for one rod. Each step is a dict:

| Step | Does |
|---|---|
| `{"pose": [...]}` | Move the tool there (joint-space move) |
| `{"pose": [...], "linear": True}` | Move the tool there in a straight line |
| `{"joints": [...]}` | Move to joint angles, degrees |
| `{"gripper": "close"}` / `"open"` | Close / open the gripper |
| `{"pause": 2.0}` | Wait, seconds |
| `{"pose": [...], "insert": True, "zones": ...}` | Push along y to the pose's y, searching for the hole on contact |

A move can add `"speed"` to override the speed for that step.

### What the program does

For each rod: pick it, move in front of its hole, **insert** (push along y
until the rod sticks out 25 mm), let go, then **regrip** five times: slide
back along the rod, grab, push again. The last regrip pushes the rod's back end
to `FINAL_STOP_Y`. Then home, and the next rod.

**Force stop:** during normal moves the robot stops when the force reaches
`THRESHOLD` and continues to the same step once it has been low for
`RESUME_DELAY`. A lost sensor signal (nothing for 0.5 s) also stops it.

**Insert search:** the `INSERT_ZONES` set push speed, `threshold` and
`contact` force by depth (y). At the `contact` force the push stops and the
tool slides to the next point of a small square spiral around the hole
(`search_step_mm` apart, up to `search_max_mm`), pushes again if the force
dropped, else tries the next point. No point left: the run stops with a
FAULT. The details and the reasons for each value are in the comments in
`main.py` and in [`waypoints.py`](src/ur_app_control/ur_app_demo_py/ur_app_demo/waypoints.py),
and the tests behind them in [`docs/`](docs/test_plan.md).

### Overriding a setting from the command line

```bash
python3 main.py --ros-args -p robot_ip:=127.0.0.1 -p force_stop:=false -p threshold:=6.0
```
Names: `robot_ip`, `force_stop`, `threshold`, `hysteresis`, `stale_s`,
`resume_delay`, `speed_j`, `acc_j`, `speed_l`, `acc_l`, `pause_s`,
`gripper_s`, `search_reset_mm`, `search_feed_mm`, `search_rot_deg`,
`log_dir`, `log_label` (defaults in `DEFAULT_PARAMS` in `waypoints.py`,
overridden by `main.py`).

---

## 6. start_env.sh

```bash
./start_env.sh [ursim|real] [--build] [--no-arduino] [--driver]
```

| Option | Does |
|---|---|
| `ursim` (default) | Start URSim in Docker, robot at 127.0.0.1 |
| `real` | Real robot; needs `ROBOT_IP=<ip>` in front |
| `--build` | `colcon build` first |
| `--no-arduino` | No bridge; `main.py` runs with `force_stop:=false` |
| `--driver` | Run UR's `ur_robot_driver` instead of the RTDE view (for the pendant's External Control program; `main.py` can't run then) |

Other environment variables: `PORT` (Arduino, default `/dev/ttyACM0`),
`UR_TYPE` (RViz model, default `ur3e`), `WS` (workspace, default
`~/robotics_project`).

**tmux:** `Ctrl+b` then `n` / `p` for the next / previous window, or `Ctrl+b`
then the window number. `Ctrl+b` then `d` detaches (everything keeps running);
`tmux attach -t ur` gets you back. Stop everything:
```bash
tmux kill-session -t ur
docker stop ursim        # if URSim is still running (docker ps)
```

### Without tmux

One terminal each:
```bash
ros2 launch ur_app_demo arduino_bridge.launch.py port:=/dev/ttyACM0
ros2 launch ur_app_demo view_rtde.launch.py robot_ip:=192.168.1.254   # RViz (optional)
python3 ~/robotics_project/main.py --ros-args -p robot_ip:=192.168.1.254
```

---

## 7. Reference

### Executables (`ros2 run ur_app_demo ...`)

| Executable | Does |
|---|---|
| `arduino_bridge` | Serial ⇄ ROS (below) |
| `rtde_joint_states` | Publishes `/joint_states` from RTDE, read-only (used by `view_rtde.launch.py`) |
| `rtde_demo <ip>` | Connection test without ROS: nudge base, 5 cm up and back |

### Topics

| Topic | Type | |
|---|---|---|
| `/arduino_force` | Float32, N | Force on the gauge, gripper weight and inertia removed. Used by `main.py` |
| `/arduino_force_raw` | Float32, N | As measured |
| `/arduino_force_inertia` | Float32, N | The removed inertia part |
| `/arduino_accel` | Vector3, m/s² | BNO055 accelerometer |
| `/arduino_distance` | Float32, m | HC-SR04 distance (logged, not used for control) |
| `/arduino_distance_raw` | Float32, µs | HC-SR04 echo time |
| `/gripper_cmd` | Int32 | In: 1 = close, 0 = open |

### Repository layout

```text
robotics_project/
├── main.py              # the program: settings, positions, steps (edit here)
├── start_env.sh         # tmux: URSim, RViz, bridge, shell
├── cyclonedds.xml       # Cyclone DDS: discovery on this machine only
├── arduino/             # force_sensor.ino (+ test sketches)
├── src/ur_app_control/ur_app_demo_py/     # ROS package "ur_app_demo"
│   ├── launch/          # arduino_bridge.launch.py, view_rtde.launch.py
│   └── ur_app_demo/
│       ├── waypoints.py         # runs a step list: moves, force stop, insert search, log
│       ├── arduino_bridge.py    # serial ⇄ ROS, inertia correction
│       ├── rtde_joint_states.py
│       └── rtde_demo.py
├── tools/               # plot_cycle.py (main.py logs), record_run.py / plot_run.py
└── docs/                # test plan and one folder per test, with data and plots
```

---

## 8. Troubleshooting

| Problem | Fix |
|---|---|
| `No module named rtde_control` | Install ur_rtde (1.2). |
| `shell not set up` from `start_env.sh` | Do 1.5 and open a new terminal. |
| Pendant says "no controller" / can't power on (URSim) | URSim's controller exits if ports 30001-30004 are taken. On WSL, Windows programs (e.g. PyCharm) can hold them. `start_env.sh` names the program; close it and run again. |
| Connection refused / timeout | Check the IP, `ping` the robot, Remote Control mode (3). |
| `waypoint ... is not reachable` | The pose is out of reach or outside the safety limits. |
| `FAULT: ... control script not running` | Robot not powered on, brakes on, protective stop, or not in Remote mode. Clear it on the pendant and run again. |
| Waits forever at the start | `force_stop` is on and no `/arduino_force` has arrived. Check the bridge window, or use `--no-arduino` in URSim. |
| Gripper step waits for `arduino_bridge` | The bridge isn't running. |
| `could not open port /dev/ttyACM0` | Arduino not plugged in / not attached to WSL (1.6), no permission (1.7), or the Serial Monitor holds the port. |
| `bad line: b'BNO055 not found'` in the bridge log | IMU wiring (A4/A5, 5V). Unplug and replug the Arduino. |
| `no opening within +-... mm` | The hole wasn't found: the hole positions are off. Re-teach `ALIGN_HOLE` / `INSERT_STOP_Y`, or check `HOLE_PITCH_X`. |
| Nodes don't see each other's topics | Every terminal needs 1.5. Then `ros2 daemon stop`. |
| `No executable found` | `colcon build --symlink-install`, open a new terminal. |
| RTDE keeps disconnecting | Seen with a USB Ethernet adapter. Try another adapter or port, or a direct cable ([decisions](docs/decisions_and_tests.md)). |

## References

- [ur_rtde](https://sdurobotics.gitlab.io/ur_rtde/)
- [URSim Docker image](https://hub.docker.com/r/universalrobots/ursim_e-series)
- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)
- [Design decisions and test results](docs/decisions_and_tests.md)
