# C6 — Remove tare

## Goal

- No tare anywhere: fixed, calibrated gauge zero (`F_OFFSET`) + full gravity term, `corrected = raw − m·a_y`.
- Pass: corrected force at rest, no contact, **|mean| < 0.1 N** (2 % of `THRESHOLD` 5 N), empty and with rod, gauge axis horizontal / down / up.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| Keep tare, only at start-up | Simple | Zero depends on pose + load at power-on; the reason for C6 | ❌ |
| **Fixed offset, gauge axis horizontal** (a_y ≈ 0 → raw = offset) | Needs no mass; direct | A tilt δ of the gauge vs TCP y leaks in m·g·sin δ (1° → ~85 mN at 0.5 kg) | ✅ |
| Offset = (F_down + F_up) / 2 (printed by C3 `measure.py`) | Cancels load **and** tilt exactly | Two big loads (±5 N): gauge hysteresis | ✅ cross-check → accuracy |
| Offset = mean(raw − m·a_y) at any pose | Any pose | Needs m (C3) first, IMU bias (C2) enters | ❌ |
| Offset in counts via `HX711::set_offset()` | Library's own zero; `get_units()` unchanged | Counts not N in the constant | ✅ |
| Offset in N, subtracted in the sketch | Readable | Own code next to a library feature | ❌ |
| Bench offset from C1 (320659 counts) | Known | Other mounting | ❌ |
| Firmware prints a_y as a 3rd field | Direct a_y | Protocol + bridge + P1 change | ❌ → a_y = (raw − corrected) / m_fw |
| Script moves the robot to the poses (`go_pose.py`) | Exact, repeatable poses | Another moving script, force stop off | ❌ user moves the robot by hand |
| Full P1 runs (`record_run.py`) + batch analysis | Robot data, clock fit | More steps; robot data not needed at rest | ❌ → 10 s force-only `measure.py` |
| 3 decimals instead of 2 | Finer noise / offset | User chose 2 decimals (C1); 0.01 N ≪ 0.1 N pass | ❌ |
| Re-zero in software (ROS) when still | No firmware change | That's a tare again | ❌ |
| `"up from pick"` keeps `"force_stop": False` | — | Only needed because the tare came later; now the rod's weight is corrected | ❌ → force stop back on |

## Setup

- Firmware [`force_sensor.ino`](../../arduino/force_sensor/force_sensor.ino): no `T`, no `tare()`, no `acc_tare`; `set_offset(F_OFFSET)`; `load = m · a_y`.
- Removed: `/force_tare` ([`arduino_bridge.py`](../../src/ur_app_control/ur_app_demo_py/ur_app_demo/arduino_bridge.py)), `"tare"` step + `tare_s` ([`waypoints.py`](../../src/ur_app_control/ur_app_demo_py/ur_app_demo/waypoints.py)), the two tare steps in [`main.py`](../../main.py) (`"up from pick"` has the force stop again).
- Robot moved **by hand / pendant**; it stands still during each measurement.
  - Gauge axis horizontal: tool pointing down (roll 180, as in `main.py`) if the gauge axis = IMU +y ∥ TCP y.
  - Check live (`rqt_plot`, README): `raw − corrected` = m·a_y ≈ 0 when horizontal, ≈ ±5 N when vertical.
- Script: [measure.py](measure.py) `LABEL` — records 10 s of `/arduino_force_raw` + `/arduino_force`, saves `data/<time>_<LABEL>.csv` + `plots/<time>_<LABEL>.png`, prints mean, noise σ, drift, `F_OFFSET`, PASS/FAIL, and repeatability over all runs with the same label. Shared code: [`tools/force_at_rest.py`](../../tools/force_at_rest.py).
- Commit: _(fill in)_.

## Method

One session gives C6 and C3 data (C3's down/up cancels the offset, so `F_OFFSET = 0` is fine for both).

**0. Flash with `F_OFFSET = 0`** (bridge stopped; the port is busy otherwise), rebuild:
```bash
arduino-cli compile --fqbn arduino:avr:uno arduino/force_sensor
```
```bash
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno arduino/force_sensor
```
```bash
colcon build --packages-select ur_app_demo && source install/setup.bash
```
- ⚠️ Until step 3, raw reads ≈ −15 N (uncalibrated offset): **don't run `main.py`** (it would stop at once anyway, |F| > 5 N).

**1. Warm-up / drift** (right after plugging the Arduino in; gauge axis horizontal, gripper empty, robot still):
```bash
python3 docs/C6_remove_tare/measure.py warmup -d 900
```

**2. Zero** — gauge axis horizontal, gripper empty. Move away and back between runs (re-approach), ≥ 5 runs:
```bash
python3 docs/C6_remove_tare/measure.py zero_empty
```
- Then with the rod gripped (`ros2 topic pub --once /gripper_cmd std_msgs/msg/Int32 "{data: 1}"`): label `zero_rod` (≈ same as empty if truly horizontal).
- The last printout of the `zero_empty` runs gives `F_OFFSET`.
- C3's down/up runs can be done in the same session ([C3](../C3_gripper_mass/README.md)): the offset cancels there.

**3. Put the values in the sketch, flash again** (step 0 commands).

**4. Pass check** — `measure.py check_<empty|rod>_<horiz|down|up>`, a few runs each: corrected must PASS (|mean| < 0.1 N).

**5. Safety re-check** (below).

## Results

One run, gauge axis horizontal, gripper empty, firmware `F_OFFSET = 0` (2026-12-05, commit `e6541f1`). Judged enough by the user.

![zero_empty](plots/20261205-115742_zero_empty.png)

| Item | Value |
|---|---|
| Raw at rest (= offset) | **+14.664 N** → `F_OFFSET` = **−306973 counts** |
| Noise at rest σ | 4.9 mN (n = 107, 10.7 Hz) |
| Drift within the run (last − first 2 s) | −0.9 mN |
| Corrected at rest | +14.788 N → a_y = (raw − corrected) / 0.5 kg = **−0.25 m/s²** |
| Repeatability, warm-up, pass check | not done (one run is enough, user 2026-12-05) |

- Takeaway: zero is stable within the run (noise σ 4.9 mN, quantised to the 0.01 N steps).
- The pose was correct (user) → the −0.25 m/s² is **IMU bias** along y → C2.
- Pass is judged on **raw** only. Corrected is left out of C6 (it carries the IMU bias, and the mass is still a guess).

## Decision / values

- `F_OFFSET` = **−306973 counts** (offset taken from raw, option A). Was: a tare at start-up and after each load change.
- Options for the zero (user chose A):

| Option | Pros | Cons | Chosen? |
|---|---|---|---|
| A. From raw | Method as planned; no mass needed | Corrected ≈ +0.12 N at rest (IMU bias × 0.5 kg) | ✅ |
| B. From corrected | Corrected ≈ 0 here | Depends on the guessed mass and the uncalibrated IMU | ❌ |
| C. A, then fix with C3's (down + up)/2 | Cancels tilt + IMU bias | C6 closes only after C3 | ❌ (C3 still prints it, as a cross-check) |

- `corrected = raw − m·a_y`, m = `GRIPPER_MASS` (+ `ROD_MASS` when closed) from [C3](../C3_gripper_mass/README.md).
- Serial protocol: only `G0` / `G1` in; out unchanged (`corrected,raw`, N, 2 decimals).

### Safety re-check (after step 3)

- Bridge + `main.py` on a free move: push the rod by hand **> 5 N** → robot stops; release → resumes.
- Pull the Arduino USB during a move → stale signal (`stale_s` 0.5 s) → robot stops.
- New: `"up from pick"` now has the force stop: lifting the rod must **not** trip it (corrected stays ≈ 0). If it trips → mass or sign wrong (see C3 Open).

## Open

- IMU y bias −0.25 m/s² → C2; it gives corrected ≈ +0.12 N at rest (0.5 kg).
- Safety re-check: after C3 and the correction-sign fix (see C3 Open).
- Re-check `F_OFFSET` after any mechanical change to the gauge or gripper.
- Offset drift over days: one `horiz` run at the start of each robot day (no reflash unless > 0.1 N).
