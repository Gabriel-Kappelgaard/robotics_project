# C5 — Distance sensor calibration

## Goal

- Calibrate the HC-SR04 (echo time → mm); then use it for the **25 mm rod protrusion** limit on insertion (independent of robot y).
- Pass (proposal): fitted error within ±2 mm at 3–5 known distances.
- S2 (Kalman with robot y) comes later, once this works.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Mount on the gripper, 2 cm in front (+y), aim at the fixture face** | Big flat target, short cable | Doesn't see rod slip in the gripper; ≥ 2 cm min range | ✅ (user) |
| Fixed on the far side, aim at the rod tip | Measures protrusion directly | Thin tip → weak / missed echo | ❌ |
| Fixed beside the path, aim at a plate on the gripper | Strong echo | Same quantity as robot y | ❌ |
| **`pulseIn`, 3 ms timeout (~0.5 m), every 50 ms (20 Hz)** | Same code as the test sketch, no library | Loop blocked ≤ 3 ms (accel line every 10 ms) | ✅ (user) |
| `NewPing` timer mode | Non-blocking, library | Timer2, ~4 mm steps, extra dependency | ❌ |
| Own pin-change interrupt on D5 | Best resolution | Custom code | ❌ |
| **Firmware sends echo µs; fit lives in the bridge (`dist_scale`, `dist_offset`)** | Re-calibrate without re-flash | Constants not in the sketch (unlike force) | ✅ |
| Speed of sound vs temperature (BNO055 temp) | ~0.2 mm/°C at 100 mm | Not relevant here (user) | ❌ |
| Robot steps distances automatically | Exact, repeatable | Moving script; RTDE drops | ❌ → robot moved by hand, 3 s per point |

## Setup

- HC-SR04: VCC 5 V, GND, Trig **D7**, Echo **D5**; on the gripper, 2 cm in front (+y), aimed along +y. Photo: `media/` _(add)_.
- Firmware [`force_sensor.ino`](../../arduino/force_sensor/force_sensor.ino): new line `echo_us` (1 field, 20 Hz, nothing if no echo within 3 ms).
- Bridge [`arduino_bridge.py`](../../src/ur_app_control/ur_app_demo_py/ur_app_demo/arduino_bridge.py): `/arduino_distance_raw` (Float32, µs), `/arduino_distance` (Float32, m) = `dist_scale · µs + dist_offset`; defaults = C5 fit (349 m/s), offset 0.
- Scripts: [measure.py](measure.py) (3 s per point, loop), [analyze.py](analyze.py) (fit + table + `plots/calibration.png`).
- Commit: _(fill in)_.

## Method

**0. Flash + rebuild** (bridge stopped):
```bash
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno arduino/force_sensor
```
```bash
colcon build --packages-select ur_app_demo && source install/setup.bash
```
- Start the bridge; check `ros2 topic echo /arduino_distance`.

**1. Points** — flat target (board / fixture face) in front of the sensor:
```bash
python3 docs/C5_distance_sensor/measure.py
```
- Move the robot by hand → keep still → type the ruler distance (mm) → Enter → 3 s recorded.
- 3–5 distances over the working range (≥ 20 mm), each ≥ 5 times with a re-approach (repeatability).
- Robot TCP y is logged per point in `data/points.csv` = **the reference** (ruler value is only a label).

**2. Fit**:
```bash
python3 docs/C5_distance_sensor/analyze.py
```
- Fits echo µs vs robot −y; prints `dist_scale` (offset 0) → bridge default; error, noise σ, repeat σ, ±2σ per label.

**3. 25 mm limit** (teach, then run):
- Put the rod at 25 mm protrusion by hand; read base_link y (pendant / RViz) and `ros2 topic echo /arduino_distance`.
- Set `INSERT_STOP_Y` and `INSERT_STOP_DISTANCE` in [`main.py`](../../main.py).
- ⚠️ Before the robot run, re-flash the force firmware (step 0) if anything else was flashed since.

## Results

**Set 2** (used), 2026-12-05: robot stepped 50 mm along y by hand, 4 points, 1 run each, 3 s. Reference = **robot TCP y** (user: trust the robot). Labels = robot −y − 28.05 mm (consistent to 0.03 mm).

![calibration](plots/calibration.png)

| Label mm | Robot −y mm | Error vs robot, fit from 75 mm | Noise σ mm | Nominal 343 m/s − label |
|---|---|---|---|---|
| 25 | 53.0 | **+10.8** (not fitted) | 2.6 | +5.7 |
| 75 | 103.1 | +0.2 | 1.3 | −5.5 |
| 125 | 153.0 | −0.4 | 1.7 | −7.0 |
| 175 | 203.1 | +0.2 | 2.1 | −7.2 |

- `analyze.py --fit-from 75`: `−y_mm = 0.17444 · µs + 32.59` → **349 m/s**; max |error| **0.4 mm** from 75 to 175 mm → passes ±2 mm (on the means).
- **Close in (label 25, ~30 mm) the sensor reads ~11 mm long** → nonlinear below ~70 mm (HC-SR04 min range 2 cm).
- Single reading: noise σ ≈ 2 mm (±2σ ≈ 4 mm), ~3 mm steps (pulseIn timing); 20 Hz, 1–3 % missing.
- Repeatability: not measured (1 run per distance).
- Set 1 (ruler labels, moved by hand; dropped, user): `data/set1/`, `plots/calibration_set1.png`; 352 m/s vs robot, max error 4.6 mm.

## Decision / values

| Item | Value |
|---|---|
| `dist_scale` | **1.7444e-4 m/µs** (349 m/s), valid ≥ ~70 mm; bridge default (2026-12-05) |
| `dist_offset` | 0 (robot gives no absolute zero; 25 mm limit will be taught at the real position) |

### 25 mm insert stop (user: y limit = precise, sensor = concept)

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Stop at robot y OR distance ≤ `stop_distance`, whichever first** | Both limits active; y precise; sensor shown working | Sensor noise (σ 2 mm) can stop a few mm early | ✅ |
| y stops, distance only logged as a check | No early stop | Sensor never acts | ❌ |
| Distance stops, y only as backstop | Sensor in charge | Less precise than the robot | ❌ |

- [`waypoints.py`](../../src/ur_app_control/ur_app_demo_py/ur_app_demo/waypoints.py): subscribes `/arduino_distance`; param `stop_distance` (m, −1 = off). Distance older than `stale_s` (no echo) is ignored; the y limit still holds. Log at the end: `stopped by y|distance`, y and distance.
- [`main.py`](../../main.py): `INSERT_STOP_Y` = **0.053 m** (insert pose y, last zone, `ABOVE_HOLE` y), `INSERT_STOP_DISTANCE` = **0.031 m** — from set 2's 25 mm point, taken in the real insert setup (user): UR y −0.05304, echo 178.8 µs × 1.7444e-4.
- 0.031 m is below the fitted range (≥ ~70 mm): it's a taught raw point, not from the fit; noise σ 2.6 mm there.
- If the distance stops it first, "up from place" also moves the open gripper the remaining y gap (straight to `ABOVE_HOLE`) → keep the two taught values matched.

## Open

- Test the insert on the robot with the stop values (check which one stops, and the gap).
- Latency (not measured; 20 Hz + ≤ 3 ms).
- Below ~70 mm the sensor reads long: keep the stop reading ≥ 70 mm, or teach the raw reading at the stop.
- Repeatability runs (2–3 per distance).
