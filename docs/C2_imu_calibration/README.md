# C2 — IMU calibration (robot moves)

## Goal

- Find how the BNO055 is mounted (IMU axes vs TCP axes) and its scale, **our own method**: the robot's known tool-frame moves are the reference.
- Also: the gauge axis vs IMU +y (misalignment) and the sign of the correction.
- Pass (proposal): after calibration, IMU vs robot acceleration residual RMS < 0.05 m/s² per TCP axis.
- No bias (user, 2026-12-05): moves only; bias cancels in the motion part (reading − rest).

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Tool-frame moves, 10 cm along x, y, z and back** (user) | Robot is the reference; gives mounting + scale; pure translation → IMU position (lever arm, TCP change C4) doesn't matter | Small signal (~1 m/s²) → scale less exact; needs time alignment; no bias | ✅ |
| Six still poses, each axis ±g; b = (r⁺ + r⁻)/2, s = (r⁺ − r⁻)/2g | Big signal (g); bias + scale; no timing | No mounting rotation; poses by hand | ❌ (user: bias not needed) |
| Hybrid: still poses + moves in one fit | Everything | More robot time | ❌ (later, if bias matters) |
| Least-squares sphere fit (any poses) | Poses free | Optimiser, harder to show | ❌ |
| BNO055 built-in calibration | No work | Not our method; black box | ❌ |
| Robot's own tool accelerometer as reference | No differentiation | Its own accuracy unknown | ❌ (in `robot.csv`, cross-check only) |
| Base-frame moves | — | Mounting w.r.t. TCP is what we need | ❌ |
| IMU at the HX711 rate (~10 Hz) | No firmware change | 2 samples per 0.25 s acceleration pulse | ❌ → own 100 Hz lines |
| Switch BNO055 to accel-only mode | Chip's self-learned offsets off | Changes the running correction | ❌ (not needed: bias cancels) |
| No filter | Raw truth | Gripper vibration ±1–2 m/s² ≫ motion 0.16 m/s² → fit unusable (30° off) | ❌ (kept as "before", `--lowpass 0`) |
| 40 ms moving average (robot only) | Simple | Leaves the IMU vibration | ❌ |
| **3 Hz Butterworth, 2nd order, zero phase (`filtfilt`), robot + IMU** | Same filter on both → no lag, no gain mismatch; library | Hides content > 3 Hz (not needed: moves are ~1 Hz) | ✅ (2 / 3 / 5 Hz give the same within 0.2°) |

## Setup

- Firmware [`force_sensor.ino`](../../arduino/force_sensor/force_sensor.ino): extra line `ax,ay,az` (accelerometer, m/s², 100 Hz) between the force lines. Mode (IMUPLUS) and correction unchanged.
  - Boot: I2C bus clear + `Wire.setWireTimeout`. With 100 Hz reads, a reset (the bridge opening the port) landed mid-read once and the BNO055 held SDA low: every boot hung until a power cycle. After the fix: 10/10 resets boot fine.
- Bridge: 3-field lines → `/arduino_accel` (`geometry_msgs/Vector3`).
- [`run.py`](run.py) `[AXES]`: from the current pose, `moveL` 10 cm along tool +x, back, +y, back, −z (up, away from the table), back (0.25 m/s, 1.0 m/s², 1 s still in between), while [`record_run.py`](../../tools/record_run.py) records robot + `/arduino_accel` + force into `data/<time>_<AXES>/`. **No force stop** → hand on the e-stop.
- [`calibrate.py`](calibrate.py): fits all ok runs, prints values, saves `plots/`.
- Commit: `97f039d` + uncommitted C2 changes. Pendant speed slider **40 %** → moves reached 0.4² × 1.0 = **0.16 m/s²** (triangular profile, ~1.6 s per leg).
- Gripper empty, start pose (base_link) −0.218, 0.244, 0.170 m, RPY −180, 0, −0.2° (tool pointing down).

## Method

**Math**

| Step | Equation |
|---|---|
| Low-pass | 3 Hz, 2nd-order Butterworth, zero phase, on robot accel (500 Hz) and IMU (100 Hz) |
| Robot acceleration, TCP frame | a = R_base←tcpᵀ · d(v_TCP)/dt |
| IMU motion part | r_dyn = r − r_rest (gravity + bias constant: orientation never changes) |
| Model | r_dyn(t) = **M** · a(t − τ) — M 3×3 (rotation · scale · cross-axis), τ = IMU lag |
| Fit | M: linear least squares (`np.linalg.lstsq`) over all samples; τ: grid −100…300 ms, min residual |
| Split | M = P · U (polar, `scipy.linalg.polar`): **U** = mounting rotation (row i = IMU axis i in TCP frame), **P** = scale / cross-axis |
| Calibrated | â = M⁻¹ · r_dyn |
| Gauge | raw_dyn = **k** · a → gauge axis k/\|k\| (in IMU frame: U·k/\|k\|); \|k\| ≈ mass (C3: 0.336 kg); sign of k vs IMU +y → sign of the correction |
| Uncertainty | σ(M) from the residuals (σ²(AᵀA)⁻¹; optimistic: filtered samples are correlated); IMU noise at rest; run-to-run std of the angles (repeatability, the honest number) |

**On the robot**

0. Flash the firmware (bridge stopped), rebuild:
```bash
arduino-cli compile --fqbn arduino:avr:uno arduino/force_sensor
```
```bash
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno arduino/force_sensor
```
```bash
colcon build --packages-select ur_app_demo && source install/setup.bash
```
1. Start the bridge; check `ros2 topic hz /arduino_accel` ≈ 100 Hz.
2. Move by hand / pendant to a start pose with ≥ 10 cm free along tool +x, +y, −z. Gripper empty.
3. ≥ 5 runs (re-run if the recorder says BAD; a run per axis is shorter: `run.py x`):
```bash
python3 docs/C2_imu_calibration/run.py
```
4. Fit:
```bash
python3 docs/C2_imu_calibration/calibrate.py
```
   - Before the filter (report): `calibrate.py --lowpass 0` → plots with `_unfiltered`.
   - Text output of both: [`data/calibrate_output.txt`](data/calibrate_output.txt), [`data/calibrate_output_unfiltered.txt`](data/calibrate_output_unfiltered.txt).

## Results

5 runs of x, y, z out and back, 2026-12-05 (1 earlier run cut off during z → `ok: false`). Synthetic smoke test before: recovered a 3° rotation, 30 ms lag, 0.336 kg.

**Before / after the low-pass** (same run)

![unfiltered](plots/timeseries_20261205-130803_xyz_unfiltered.png)
- Without filter: the IMU (blue / orange) shows ±1–2 m/s² vibration during every move, 10× the robot's 0.16 m/s² (black). The fit chases the vibration.

![filtered](plots/timeseries_20261205-130803_xyz.png)
- 3 Hz low-pass: calibrated IMU (orange) follows the robot (black) on all 3 axes. "Before" (blue) = assuming IMU axes = TCP axes: x and y swapped, z inverted.
- Bottom: raw force follows k·a (black) on the x leg; the sketch's corrected (orange, unfiltered, wrong sign) is 4× noisier than raw.

**Fit summary**

![calibration unfiltered](plots/calibration_unfiltered.png)
![calibration](plots/calibration.png)
- Residual after calibration 0.019–0.029 m/s² < 0.05 → **PASS** (with low-pass). Lag minimum is clear at 35 ms.

| Item | No filter | **3 Hz low-pass** |
|---|---|---|
| IMU +x | TCP +y, 30.5° off | **TCP +y, 0.36°** |
| IMU +y | TCP +x, 14.1° off | **TCP +x, 0.41°** |
| IMU +z | TCP −z, 32.1° off | **TCP −z, 0.43°** |
| Scale x / y / z | 0.83 / 0.65 / 0.22 | **0.955 / 0.991 / 0.959** (σ 0.005) |
| Repeatability: angle std over 5 runs | 11 / 4 / 9° | **0.6 / 0.7 / 0.6°** |
| Residual RMS after (TCP x / y / z) | 0.41 / 0.71 / 1.27 m/s² | **0.025 / 0.029 / 0.019 m/s²** |
| IMU noise at rest σ | 0.056 / 0.057 / 0.040 m/s² | 0.013 / 0.013 / 0.012 m/s² |
| IMU lag τ | 40 ms | **35 ms** |
| Gauge axis | IMU −y, 4.6° | **IMU −y, 0.41°** |
| \|k\| (mass seen by the gauge) | 0.114 kg | **0.337 kg** (C3 scale: 0.336 → independent check ✅) |
| Gauge lag (HX711) | 205 ms | 205 ms |

- Mounting: IMU x ↔ TCP y swapped, z inverted (det U = +1, a proper rotation). Head turned 90° when mounted (user). Fixed w.r.t. the tool frame: holds at any wrist angle; redo after remounting.
- Scale 0.96–0.99 at 0.16 m/s²; consistent with the 3 % low |g| seen at rest (9.50 m/s²).

## Decision / values

- Calibration (3 Hz low-pass): **M** = [[−0.005, 0.955, −0.001], [0.991, −0.013, −0.020], [0.009, −0.008, −0.960]] (IMU = M · TCP accel); â = M⁻¹ · r.
- **Gauge axis = IMU −y within 0.4°** → the correction can keep using a_y alone; misalignment leak ≤ sin 0.4° · 3.3 N ≈ 23 mN.
- **Correction sign (for S1): `corrected = raw + m·a_y`** — measured with motion (raw ≈ −0.337·a_y), agrees with physics and C3/C6. The sketch still has `raw − m·a_y`.
- For S1 (not changed here):
  - a_y must be **low-passed** before the correction: unfiltered vibration × 0.34 kg ≈ ±0.5 N spikes.
  - The gauge responds **~170 ms later** than the IMU (205 vs 35 ms): delay / filter a_y to match, or the correction is mistimed during moves.

## Open

- M in the sketch: not needed for the correction (gauge ∥ IMU y within 0.4°); only if S1 compares IMU with robot motion.
- Optional: repeat at 100 % slider (1.0 m/s², 6× the signal) to tighten the scale.
- Bias not calibrated (user choice): matters for the gravity part of the correction (C6 saw −0.25 m/s² on y → 0.08 N at 0.336 kg).
- Safety re-check after flashing (firmware loop changed): push > 5 N stops, USB unplugged stops, lifting the rod doesn't trip.
