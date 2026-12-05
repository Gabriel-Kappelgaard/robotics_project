# C1 — Force units

## Goal

- Force topics in newtons from the earlier bench calibration.
- Pass: known weight reads within **±2 %** of m·g; push reads positive.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Reuse earlier bench calibration** (11 masses, 0–2 kg, push) | Done, R² = 1, many points | Different mounting → needs a spot check here | ✅ |
| Full re-calibration on the robot (many masses) | Calibrates this exact mounting | Slow, needs fixtures; RTDE drops | ❌ (only if spot check fails) |
| Sheet value 20897 counts/N | — | Rounded (205 counts/g, g = 9.81) → 0.18 % off | ❌ |
| **Refit slope, actual masses, g = 9.80665** | Exact; gives slope uncertainty | — | ✅ → 20934 counts/N |
| Use the bench offset (320659 counts) as fixed zero | No tare | Different setup → offset differs; is C6's job | ❌ (C6) |
| Spot check on step size (on − off) | Cancels tare/offset and slow drift | Needs weight on/off in one run | ✅ |
| Repeatability of the sensitivity (≥ 5 known-weight runs) | Full calibration report | Not possible in this setup; the scale doesn't drift | ❌ → repeatability on noise only |
| Integer mN (N × 1000) on Int32 | 1 mN resolution | Unit is easy to misread; ×1000 in the firmware | ❌ (was used up to C1) |
| **N with 2 decimals on Float32** | Units read directly | 0.01 N steps > noise σ 3.3 mN → noise at rest is quantised | ✅ (user's choice) |
| Spot check on `/arduino_force_raw` | No IMU correction noise (P1: corrected ±10–20 mN) | — | ✅ |
| HX711 in 80 Hz mode | Faster force stop (Y2) | ~2–3× more noise (datasheet); board change | ❌ for now → Y2 |

## Setup

- Calibration data: [data/earlier_calibration.csv](data/earlier_calibration.csv), [data/earlier_noise.csv](data/earlier_noise.csv) (bench, push, other mounting).
- Firmware: [`force_sensor.ino`](../../arduino/force_sensor/force_sensor.ino), `F_CAL_FACTOR = -20934` (unchanged, comment now cites this doc). Commit `bee9962` + working tree.
- HX711: **10 Hz mode** (P1 run: 10.6–11.6 samples/s). Confirm: RATE pin / jumper to GND.
- Scripts: [plot_calibration.py](plot_calibration.py) (earlier data), [analyse_runs.py](analyse_runs.py) (robot runs).

## Results — earlier calibration (refit)

![earlier calibration](plots/earlier_calibration.png)

| Item | Value |
|---|---|
| Sensitivity | **20934 ± 8 counts/N** (= 205.29 counts/g) → the existing `F_CAL_FACTOR` already matched |
| Fit residuals | σ 8.3 mN, max 11.3 mN over 0–19.6 N (≤ 0.06 % FS) |
| Noise at rest | σ **3.3 mN** (n = 19); ±2σ = 6.6 mN. Drift +13 mN over the 19 readings |
| Uncertainty of gain | 0.04 % (slope) → negligible vs ±2 % pass |

- Takeaway: units were already right; the open question is only whether **this mounting** has the same sensitivity → spot check.
- Residuals > noise: counts were rounded to 100 (≈ 5 mN), plus placement/hysteresis.

## Method

- Refit the earlier bench data ([plot_calibration.py](plot_calibration.py)); compare with `F_CAL_FACTOR`.
- Robot runs (noise, known-weight spot check): **not done** — decided 2026-12-05 the bench data is enough (accuracy, noise, linearity above; the scale doesn't drift). [analyse_runs.py](analyse_runs.py) is kept for a later spot check.

## Decision / values

- `F_CAL_FACTOR` stays **−20934 counts/N**.
- Units: firmware now sends **N with 2 decimals** (`Serial.print(f, 2)`); bridge publishes `std_msgs/Float32`. Was integer mN (N × 1000) since `c4c7d41`.
- Changed: `force_sensor.ino`, `arduino_bridge.py`, `waypoints.py` (Float32, `hysteresis` 0.05 N), `waypoints.launch.py` (float), `main.py`, `plot_run.py` label, P1 mock, top README.
- Arduino re-flashed and ROS package rebuilt with this change (2026-12-05). Old firmware + new bridge would read 5000 N.
- ⚠️ **Thresholds** now in N: `THRESHOLD` 5.0, `CONTACT_THRESHOLD` 4.0, `INSERT_ZONES` 5.0/4.0 (same forces as before). They were tuned by trial (0.512 → 0.5 → 0.7 → 5 N), not derived → **redo in S3**. 5 N ≈ weight of 510 g.
- Safety re-check (next robot run): with `main.py` on a free move, push the rod by hand above 5 N → robot must stop; release → it resumes. Pull the Arduino USB → stale signal (`stale_s` 0.5 s) must stop it.

## Open

- ✅ Safety re-check done 2026-12-05 (firmware + bridge `d2809ae`): force stop, stale signal, rod lift.
- Offset in this mounting (bench: 320659 counts) → C6 (needs raw counts out of the firmware).
- HX711 80 Hz mode → Y2.
- Noise at rest with 0.01 N steps: σ ≈ 3 mN is below one step → quantised; if C2/S1 need finer noise data, use 3 decimals.
