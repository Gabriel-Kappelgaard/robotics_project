# S1 — Sensor fusion demo

## Goal

- Standalone experiment (not in pick/insert): show the inertial correction removes the gripper's own inertia from the force.
- ⚠️ Axes swapped vs the first plan: gauge axis = IMU −y = **tool x** (C2). So:
  - move along **tool x** → raw and corrected clearly differ, corrected stays flat;
  - move along **tool y** and **tool z** (up) → raw ≈ corrected (user added z).
- Pass: x move: rms corrected ≤ 0.5 · rms raw; y and z moves: peak |raw − corrected| < **25 % of the x raw peak** (≈ 85 mN at 100 %; motion part, rest value removed). Was a fixed 30 mN: can't hold at 100 % (vibration grows with speed) → user chose the relative rule.
- Test at pendant slider **100 %** (40 % was a first try, deleted).

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Correction in the bridge** (`raw + m·filtered a_y`, 100 Hz accel lines) | No reflash; filter + masses are ROS parameters; scipy | Masses now in Python; sketch's corrected field ignored | ✅ (user) |
| Correction in the sketch (ring buffer) | Next to the sensor | Reflash per tuning; more C | ❌ |
| Kalman with robot target accel (`kalman-proposal`, 63777c2) | Clean input, no vibration | RTDE in the bridge (link drops); much more code | ❌ |
| Offline only | No code change | Live `/arduino_force` stays wrong | ❌ (analysis does it anyway) |
| a_y filter: moving average 0.34 s | One parameter = low-pass (first zero 2.9 Hz) + delay 0.17 s (gauge lag) | Fitted at 40 %; flattens the 0.3 s pulses at 100 % | first ✅ (best on C2 runs), replaced |
| a_y filter: **Butterworth 2 Hz (causal) + 40 ms delay** | Best on x at 100 % (corr/raw 0.15); scipy `sosfilt` with state | Two parameters | ✅ (user, after the 100 % runs) |
| Inertia term on its own topic `/arduino_force_inertia` (N) | rqt: raw, corrected, inertia on one N scale; a_y in m/s² is mostly vibration | One more topic | ✅ (user) |
| a_y filter: Butterworth 2 Hz + 60 ms delay | — | Two parameters | ❌ 9.4 mN |
| a_y filter: Butterworth 3 Hz, no delay | — | Mistimed | ❌ 16 mN |
| No filter (sketch, sign fixed) | — | Vibration × m | ❌ 86 mN, worse than raw (49 mN) |
| Fixed start pose (joint angles, `moveJ`) | Same pose every run, always ≥ 10 cm free | Pose fixed in code | ✅ (user) |
| Reuse C2 `run.py` (+ `--out`) and P1 recorder | Tested moves + logging | — | ✅ |
| Remove the IMU bias (−0.23 m/s² → corrected ≈ −0.08 N at rest) | Corrected ≈ 0 at rest | That's a tare again | ❌ recorded only |

## Setup

- Firmware: `ede12dd` sketch flashed 2026-12-05 (masses, `F_OFFSET`, 100 Hz accel). Its corrected field (old sign) is not used.
- [`arduino_bridge.py`](../../src/ur_app_control/ur_app_demo_py/ur_app_demo/arduino_bridge.py): `/arduino_force_inertia` = −m · a_y_f, `/arduino_force` = raw − inertia; a_y_f = a_y → Butterworth 2 Hz (causal) → 40 ms delay; m from `/gripper_cmd` (0.336 / +0.060 kg). Parameters `gripper_mass`, `rod_mass`, `lowpass_hz`, `delay_s`.
- [`run.py`](run.py) `[AXES]` (default `xyz`): `moveJ` to `START_Q` (base_link −0.218, 0.244, 0.170 m, tool down = C2's pose), then C2 [`run.py`](../C2_imu_calibration/run.py) → 10 cm along tool +x and back, +y and back, −z (up) and back, recorded into `data/`. **No force stop** → hand on the e-stop.
- [`analyze.py`](analyze.py): `plots/<run>.png` (x | y | z move; force, accel, speed) + PASS/FAIL table.
- Gripper empty. Commit: _(fill in)_.

## Method

0. Rebuild + restart the bridge:
```bash
colcon build --packages-select ur_app_demo && source install/setup.bash
```
```bash
ros2 launch ur_app_demo arduino_bridge.launch.py port:=/dev/ttyACM0
```
1. Live view for the video (x axis ~20 s):
```bash
ros2 run rqt_plot rqt_plot /arduino_force_raw/data /arduino_force/data /arduino_force_inertia/data
```
   - x move: inertia ≈ raw (±0.33 N), corrected flat; y, z: inertia ≈ 0.
2. Slider **100 %**, ≥ 3 runs (re-run if the recorder says BAD):
```bash
python3 docs/S1_fusion_demo/run.py
```
3. Analyse:
```bash
python3 docs/S1_fusion_demo/analyze.py
```
4. 🎥 Video: robot moving + rqt_plot side by side (one 100 % run): recorded and uploaded by the user, 2026-12-05 (not in the repo). Stored on the user's drive.
5. Safety re-check (below).

## Results

**Final: 100 % slider** (1.0 m/s²), gripper empty, bridge filter **Butterworth 2 Hz + 40 ms**, 2026-12-05. Recorded corrected matches the offline filter within 6–8 mN rms → the new bridge was live.

| Run | x: rms raw → corr (mN) | corr / raw | y: peak \|raw − corr\| (mN) | z: peak (mN) |
|---|---|---|---|---|
| 140143 | 162 → 18 | 0.11 | 28 | 71 |
| 140323 | 164 → 28 | 0.17 | 26 | 59 |
| 140359 | 162 → 24 | 0.15 | 28 | 43 |

![140143](plots/20261205-140143_xyz.png)
- x: ✅ raw swings ±0.33 N (= m · 1 m/s²), corrected stays within ~±0.05 N of rest. Better than predicted (0.15).
- y: ✅ < 30 mN in all 3 runs.
- z: ✅ 43–71 mN < 25 % of the x raw peak (≈ 85 mN); vibration at full speed (±3 m/s² on z) leaks through (would fail a fixed 30 mN).
- **PASS: 3/3 runs, x y z.** (Old MA 0.34 s runs: z fails in 2 of 6: 136, 95 mN.)
- Corrected at rest −0.07 N (IMU bias), as before.

**Before: same, bridge filter MA 0.34 s (40 % runs deleted, user). Plots: corrected = as recorded (MA 0.34 s); the a_y row shows the new filter (2 Hz + 40 ms).**

| Run | x: rms raw → corr (mN) | y: peak \|raw − corr\| (mN) | z: peak (mN) |
|---|---|---|---|
| 134756 | 163 → 43 | 25 | 60 |
| 134815 | 164 → 54 | 31 | 50 |
| 134838 | 163 → 48 | 30 | 136 |
| 135040 | 163 → 47 | 46 | 43 |
| 135132 | 163 → 43 | 30 | 95 |
| 135215 | 161 → 47 | 45 | 54 |

![135040](plots/20261205-135040_xyz.png)
- x: ✅ every run, corrected ≈ 0.29 · raw (raw ±0.33 N = m · 1 m/s²).
- y, z: ❌ vs the fixed 30 mN (z still fails 2/6 with the 25 % rule): the vibration grows with speed (±3 m/s² on z) and leaks m · filtered a_y ≈ 40 mN (median) into corrected.
- The 0.34 s average was fitted at 40 % (0.8 s pulses); the 100 % pulses are ~0.3 s → it flattens them (corrected only halves the x peaks).
- Floor: a free 50-tap linear filter (lstsq, cross-validated) gets x to 24–30 mN rms → vibration, not filter shape, limits it.

Filter trade-off (offline, 6 runs at 100 %):

| a_y filter | x: corr / raw rms | y, z leak median / max (mN) |
|---|---|---|
| MA 0.34 s (these runs) | 0.29 | 39 / 132 |
| MA 0.25 s + 40 ms delay | 0.19 | 45 / 147 |
| **Butterworth 2 Hz + 40 ms** (now) | **0.15** | 37 / 175 |
| Butterworth 3 Hz + 80 ms | 0.16 | 61 / 203 |
| MA 0.5 s | 0.64 | 36 / 88 |

- Analysis fixes: window 0.3 s before → 0.8 s after the move (40 % run caught the previous move's tail); moving = |v| > 0.05 m/s (0.01 caught speed glitches at 100 %).
- RTDE drop in the last rest once: ur_rtde aborts `run.py` (core dump), the recorder runs on until Ctrl+C; data kept if all moves were done.

## Decision / values

- Correction moved from the sketch to the bridge: `corrected = raw + m · a_y_f`, a_y_f = Butterworth 2 Hz (causal) + 40 ms delay (`lowpass_hz` 2.0, `delay_s` 0.04).
- New topic `/arduino_force_inertia` = −m · a_y_f (N).
- Pass rule y/z: peak leak < 25 % of the x raw peak (user).

### Safety re-check (after the bridge change)

- Bridge + `main.py` on a free move: push the rod > 5 N → robot stops.
- Unplug the Arduino USB during a move → robot stops (stale 0.5 s).
- `"up from pick"`: lifting the rod must **not** trip the force stop.

## Open

- Unused corrected field + masses in the sketch: kept (removing it changes the line format the bridge reads); comment now says it's unused and has the wrong sign.
- IMU bias −0.23 m/s² on y → corrected ≈ −0.08 N at rest (not removed).
- ✅ Safety re-check done 2026-12-05 (firmware + bridge `d2809ae`): force stop, stale signal, rod lift.
