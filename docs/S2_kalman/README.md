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

- Data: Y1 in-process csv log from `waypoints.py` (columns `t`, `y`, `distance`; rename `COL_*` in `kalman.py` if Y1 differs).
- Run: `python3 docs/S2_kalman/kalman.py <log.csv> [--q-mm 0.1] [--r-mm 2.0]` → prints std sensor vs Kalman, writes `plots/<log>_kalman.png`.
- Checked on synthetic data (20 Hz, σ 2 mm, 3 mm steps): sensor std 2.3 mm → Kalman 0.5 mm.

## Results

- _(add: plot from a real Y1 run)_

## Open

- Below ~70 mm the sensor reads long (C5: +11 mm at ~30 mm), so most of the insert is outside the fit. The "std vs robot y" still shows the noise drop; the absolute 25 mm needs the taught point or extra C5 points 20–80 mm.
- Protrusion = d + constant (fingers on the rod end, sensor 2 cm ahead) → measure the constant once with a ruler.
- New sensor sample detected by a change in value (repeated equal readings are skipped); use a sample-age column if Y1 logs one.
