# Decisions and tests

> **Superseded (2026-12-05).** Draft from before the test day; parts are out of date (e.g. tare, mN units, wiggle, UR5e). Current state: [test_plan.md](test_plan.md) and the topic folders.

A log of the design decisions made so far and what has (and hasn't) been
tested. Built from the git history (all branches) and session notes, up to
2026-12-05 (commit `74669d5`, branch `gripper-and-wiggle`). Things only said
out loud and never committed are not in here.

"Robot" means the real UR at 192.168.1.254; "URSim" the simulator; "mocked"
means unit-style runs against fake `rclpy` / `ur_rtde` / serial.

---

## 1. Decisions

### Robot control

| Decision | Why | Commit |
|---|---|---|
| Control the robot with **ur_rtde** only (`moveJ`, `moveJ_IK`, `moveL`, `speedL`); drop MoveIt, pymoveit2 and `ur_robot_driver` | Simpler, fewer moving parts, force stop can live in the same node | `7e9a469` |
| Waypoints are given in **ROS `base_link`** (as shown in RViz) and converted to the UR base frame in code | Matches what you see in RViz | `7e9a469` |
| Force stop is **built into `waypoints.py`**: stop at threshold, resume to the same waypoint when the force drops, stop on a stale sensor signal, FAULT on lost link / protective / emergency stop | One node owns the robot; `stop_on_force` and `rtde_force_stop` merged into it | `7e9a469` |
| **`main.py`** at the repo top level holds settings, poses and the step list; imports `waypoints` straight from `src/`, so no rebuild | Edit-and-run workflow | `b78d8b3` |
| Step kinds: `joints`, `pose`, `pose`+`linear`, `pose`+`insert`, `gripper`, `tare`, `pause`; per-step `speed` and `force_stop` overrides | Pick and place as a flat list | `b78d8b3`, `ca6c479`, `d34b2f7` |
| Speeds, pause, gripper wait are ROS parameters (old constants as defaults); `run(steps, **settings)` runs any list | Same code for `main.py` and `ros2 run ur_app_demo waypoints` | `b78d8b3` |
| A gripper step waits until `arduino_bridge` subscribes to `/gripper_cmd` | So the command can't be lost | `b78d8b3` |
| Gripper, tare and pause steps don't wait for a low force; only moves do | The load changes during those steps | `ca6c479` |
| `speedL` gets a time argument `SPEED_T = 0.1 s`; no per-tick keep-alive `speedL` | With time 0 the robot-side loop never yields and the controller stops with **C271A1** | `745e25e` |
| No collision checking; every path must be checked by hand | KISS | `main.py` docstring |

### Force sensor and Arduino

| Decision | Why | Commit |
|---|---|---|
| Uno R3 + HX711 strain gauge + BNO055 (IMUPLUS) streams force in mN at 115200 baud | Existing `Int32 /arduino_force` interface kept | `c4c7d41` |
| Sketch sends `corrected,raw`; bridge publishes `/arduino_force` (corrected) and `/arduino_force_raw`; `start_env.sh` opens rqt_plot of both | See the correction working | `cfab637` |
| Inertial correction: `corrected = raw − m·(a_y − a_tare)`, with `m` = gripper mass, + rod mass while the gripper is closed | Remove the load's own weight/inertia | `c4c7d41`, `ca6c479` |
| Force is **signed** (push +, pull −); `waypoints` compares **`abs(force)`** to thresholds | A sideways hit bends the gauge either way; a negative hit didn't stop the robot | `ca6c479`, `d34b2f7` |
| **Tare** command (`T`, `/force_tare` `std_msgs/Empty`, `"tare"` step) zeros gauge and acceleration; tare after lifting the rod and after releasing it | Lifting the rod tripped the stop (+980 mN) | `ca6c479` |
| `"up from pick"` has `"force_stop": False` | Rod weight lands on the gauge before "zero with rod" tares it | `d34b2f7` |
| Gauge axis is the **BNO055 +y** axis (was z, negated); `F_CAL_FACTOR` negative (−20934 counts/N) so pushing reads positive | Matches the mounting | `80ad3eb` |
| `GRIPPER_MASS = 0.5 kg` (**guess, TODO measure**), `ROD_MASS = 0.1 kg` | — | `cfab637`, `dd3ee78` |
| Gripper servo on pin 9 (TODO check wiring); open 50°, closed **115°** (was 110°); angles found with `gripper_test.ino` | — | `c5be70f`, `d47c0a4` |
| Kalman filter (move fusion to the bridge, robot target TCP acceleration as model input, 2-state filter with filterpy) — **proposed only, not implemented** | Better correction if needed later | `63777c2` (branch `kalman-proposal`) |

### Insertion strategy

| Decision | Why | Commit |
|---|---|---|
| First approach: force-triggered **wiggle** (stop at `wiggle_threshold`, twist wrist 3 back and forth, resume) | — | `6bb11fa`, `c5be70f` |
| **Wiggle replaced** by an x/z **search insert** that keeps the orientation | The wiggle could "fix" misalignment by entering the hole at an angle | `80ad3eb` |
| Insert = push along `base_link` y with `speedL`; on contact slide in x/z along a square spiral around the hole's x/z; after 0.3 s push on if the force dropped, else next offset; no offset left → FAULT | — | `80ad3eb` |
| Search shrunk to ±1 mm (was ±2 mm); now 0.25 mm steps | Hole tolerance is small | `745e25e`, `d47c0a4` |
| **Restart the search** when a contact is `SEARCH_RESET_MM` (1 mm) further in, centred on the x/z that got there | Fiddling deeper in no longer uses up the first search's tries | `ca3290a` |
| Each slide also **feeds** `SEARCH_FEED_MM` (0.25 mm) along y and turns wrist 3 ±`SEARCH_ROT_DEG` (0.5°) on alternate slides | Helps it slip in | `d47c0a4` |
| **No backoff** at threshold: slide on to the next offset without feed (was: back off 1 mm) | Faster, keeps pressure | `d47c0a4` |
| Thresholds raised to **5 N stop / 4 N contact** (were 500 mN / 200 mN) | Tuning | `d47c0a4` |
| **Insert zones**: push speed, stop threshold and contact threshold by depth (`until_y`) | Different behaviour at the hole mouth vs deep in | `74669d5` — values are placeholders, all equal (0.02 m/s, 5000/4000 mN), TODO tune |

### Current poses (main.py, base_link, m / deg)

| Pose | Value |
|---|---|
| HOME / ABOVE_PICK | `[-0.314, 0.325, 0.18, -180, 0, 0]` |
| PICK | `[-0.314, 0.325, 0.132, -180, 0, 0]` |
| ALIGN_HOLE | `[-0.369, 0.163, 0.176, -180, 0, -90]` |
| INSERTED_IN_HOLE | `[-0.369, 0.043, 0.176, -180, 0, -90]` |
| ABOVE_HOLE | `[-0.369, 0.043, 0.241, -180, 0, -90]` |

Hole is entered along −y at yaw −90° (`d47c0a4`).

### Environment and tooling

| Decision | Why | Commit |
|---|---|---|
| ROS 2 Jazzy, **Cyclone DDS on loopback** (`cyclonedds.xml`) instead of the Fast DDS discovery server | Simpler, reliable on WSL | `7e9a469` |
| Workspace + DDS settings go in `~/.bashrc`; `start_env.sh` checks for them and stops early | Instead of typing prefixes in every tmux window | `4f0992b` |
| `start_env.sh [ursim\|real] [--build] [--no-arduino] [--driver]`; `UR_TYPE` (default `ur5e`) for the RViz URDF | Other UR models | `7e9a469`, `fa88e28`, `853d6d0` |
| `--driver` runs `ur_robot_driver` (External Control, port 50002) instead of the RTDE view; prints the host IP for the pendant | Debugging the robot connection; can't run alongside `main.py` | `853d6d0` |
| In ursim mode, `start_env.sh` checks ports 30001–30004 (WSL and Windows side) before starting | URSim's controller exits if they're taken (PyCharm held 30001) | `5af52ea` |
| Robot IP **192.168.1.254** (code default); laptop on 192.168.1.x — look it up with `ip route get <robot ip>` | Confirmed 2026-12-04 | memory note |
| Code style: use existing libraries, KISS | `CLAUDE.md` | `2abffac` |

---

## 2. Tests and findings

### On the real robot

| What | Result | When / commit |
|---|---|---|
| Force stop on a waypoint run | **Works** | `62f84f9` (2026-12-04) |
| Pick and insert run with `main.py` | Ran; poses adjusted by hand | `034c648`, `853d6d0` |
| Lifting the rod | Tripped the force stop (corrected jumped to ~+980 mN) → led to signed force, IMU sign flip and tare steps | `ca6c479` |
| Insertion hit | Read **negative** and didn't stop the robot → `abs(force)` | `d34b2f7` |
| `speedL` with time 0 | Controller stopped with **C271A1** → `SPEED_T = 0.1 s` | `745e25e` |
| `ur_robot_driver` (External Control, reverse IP = laptop) | Connected, then crashed: RTDE kept dropping | 2026-12-04, memory note |
| RTDE link stability | 10–17 robot-side disconnects per 2 min with ur_rtde. Packets **delayed, not lost** (0.1–1 s pauses, seen from Windows and WSL at the same moments). Pings to the router also spiked (~240 ms), so the hold-up is the laptop / USB Ethernet adapter / switch, not the robot or WSL. Turning off EEE and Idle Power Saving helped ping but not the drops. | 2026-12-04, memory note |
| Robot model at .254 | FK from live joints matched the RTDE TCP only with **UR3e** link lengths (TCP 175 mm along tool z). Labelled UR5e; **not confirmed** | 2026-12-04, memory note |
| WSL clock | WSL monotonic clock ~6 % fast vs robot; Windows clock matches | 2026-12-04, memory note |

### In URSim

| What | Result | Commit |
|---|---|---|
| Waypoint run, force stop/resume, stale-signal stop, `base_link` → base conversion | Pass (URSim 5.26) | `7e9a469` |

### Mocked / simulated only (not on the robot)

| What | Commit |
|---|---|
| `main.py` step list, gripper and pause steps | `b78d8b3` |
| Wiggle | `6bb11fa` |
| IMU calibration data collection script | `7c00c79` |
| Search insert against a simulated hole (soft wall, stiff wall, hole out of range) | `80ad3eb` |

### Not yet tested / open

- **IMU inertial correction is unverified on the robot.** Its sign was flipped
  twice (`ca6c479`, `80ad3eb`) without a robot check, and `GRIPPER_MASS` is a
  guess. Proposed calibration (not yet approved):
  1. Gauge scale with a known weight → `F_CAL_FACTOR`.
  2. Check BNO055 +y lines up with the gauge axis (5° off leaks ~500 mN).
  3. With no contact, step the wrist through orientations and fit
     `raw ≈ α·(raw − corrected)`; true mass = α·m (α ≈ −1 means the sign is
     flipped). Once with the gripper empty, once holding the rod.
  4. While moving, corrected should stay within about ±50 mN.
- Insert zones: values are placeholders, need tuning on the robot.
- Restart-search, feed + wrist-3 turn and no-backoff behaviour: confirm on the
  robot that they help.
- RTDE drops: not yet tried another USB port/adapter, a direct cable to the
  robot, USB selective suspend off, `wsl --shutdown`.
- Confirm the robot model at .254 (UR3e vs UR5e) and the TCP offset set on the
  pendant.
- Gripper servo pin wiring (TODO in the sketch).
- Kalman filter: proposal only.
