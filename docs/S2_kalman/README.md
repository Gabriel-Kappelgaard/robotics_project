# S2 — Distance sensor + Kalman (proof of concept)

## Goal

- Rod sticks out **25 mm** on the insertion side; the distance sensor is an extra reference next to robot y.
- Show a Kalman filter that fuses sensor + robot y motion.
- Pass (proposal): Kalman estimate less noisy than the sensor alone (std vs robot y); final protrusion 25 mm ± tolerance (TBD, checked in Y1).

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Offline filter on the Y1 csv log** (`kalman.py`) | No robot code change; re-tune Q/R on the same runs; reuses Y1 logging | Not live | ✅ (user: proof of concept, reuse Y1) |
| Live filter in `waypoints.py`, `/arduino_distance_kf` | Live in rqt_plot | Runtime change; Y1 is editing that file | ❌ |
| Live in the bridge | Next to the sensor | Bridge has no robot y; 2nd RTDE client broke `main.py` (S4) | ❌ |
| Standalone demo at 80–200 mm (C5 range), no rod | Sensor in its calibrated range | Not the insert | ❌ |
| Estimate drives the insert stop | Sensor "in charge" | y stop is precise (C5 decision) | ❌ → shown only |
| Own `record_run.py` recording | Exists (P1) | 2nd RTDE client → "robot link lost" | ❌ |
| filterpy `KalmanFilter` | Tested library | New dependency (`pip install --user --break-system-packages filterpy`) | ✅ |

## Filter

| Item | Value |
|---|---|
| State | d = gripper-to-face distance (m) |
| Predict | d⁻ = d + (y_k − y_{k−1}) (robot motion as input u, B = 1), P⁻ = P + Q |
| Update | z = `/arduino_distance`; K = P⁻ / (P⁻ + R); d = d⁻ + K (z − d⁻) — only when a new sensor value arrives |
| R | (2 mm)² — C5 noise σ 1.3–2.6 mm |
| Q | (0.1 mm)² per log row — robot error + rod slip; tune with `--q-mm` |
| Reference | robot y shifted by median(d − y) (robot has no absolute zero) |

## Setup

- Data: Y1 in-process log `docs/Y1_full_cycle/data/<run>/ticks.csv` (one row per 20 ms tick; `t`, `y`, `distance`, `distance_age`).
- Run: `python3 docs/S2_kalman/kalman.py docs/Y1_full_cycle/data/<run> [--t0 S --t1 S] [--q-mm 0.1] [--r-mm 2.0]` (window = gripper at the hole) → prints std sensor vs Kalman, writes `plots/<run>_kalman.png`.
- Checked on synthetic data (20 Hz, σ 2 mm, 3 mm steps): sensor std 2.3 mm → Kalman 0.5 mm.

## Results

**Run `20261205-200030_log_check`** (Y1 log, full cycle: insert + 5 regrips + final push, distance stop off, no RTDE drops), window 13.5–202.3 s (first insert → final release):

![kalman](plots/20261205-200030_log_check_kalman.png)

| Q σ (mm/tick) | R σ (mm) | std vs robot y: sensor | Kalman |
|---|---|---|---|
| **0.1** | **2** | 2.93 mm | **2.01 mm** |
| 0.3 | 2 | 2.93 mm | 2.23 mm |
| 1.0 | 2 | 2.93 mm | 2.50 mm |
| 0.1 | 3 | 2.93 mm | 1.93 mm |

- Kalman is less noisy than the sensor (2.0 vs 2.9 mm) → pass criterion 2 ✅ (proof of concept).
- Sensor tracks robot y in every push; offset d − y = −27 … −31 mm over 15–135 mm (in this setup nearly linear, unlike C5's +11 mm at 30 mm).
- What's left in the Kalman std is mostly the offset shifting by ±2 mm between pushes (sensor systematic error), which no filter on this sensor removes; the noise itself is smoothed.
- Sensor noise in the real setup σ ≈ 2.9 mm (C5 bench: 1.3–2.6 mm); R = (3 mm)² gives about the same result.

## Open

- Final protrusion 25 mm: ✅ confirmed by a photo at the end of a run (user's drive, not in the repo); tolerance not quantified. End of this run: sensor 20.2 mm, Kalman 21.7 mm, robot y 45.6 mm.
- Protrusion = d + constant (fingers on the rod end, sensor 2 cm ahead) → measure the constant once with a ruler.
- New sensor sample = `distance_age` < 20 ms (one tick). `t` (robot clock) freezes during RTDE drops → discard those runs.
