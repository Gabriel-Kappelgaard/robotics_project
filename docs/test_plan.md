# Test plan (from 2026-12-05)

Order: **components → subsystems → whole system**. Within a level, any order.
One chat per topic; this file is the index. Status: ⬜ todo · 🟨 in progress · ✅ done · ❌ dropped.

Robot: **UR3e** at 192.168.1.254 (confirmed 2026-12-05).

---

## 0. How each topic is documented

- One folder per topic: `docs/<id>_<name>/`
  - `README.md` — notes (template below)
  - `data/` — raw logs
  - `plots/` — png made by a script (re-runnable)
  - `media/` — photos, videos (kept on the user's drive, not in the repo)
- README template (bullets / tables only):

| Section | Content |
|---|---|
| Goal | One line + pass criterion |
| Ideas considered | Table: idea · pros · cons · chosen? |
| Setup | Photo, settings, commit hash |
| Method | Steps |
| Results | Plots + one-line takeaway each |
| Decision / values | What changed in code, new constants |
| Open | Leftovers |

---

## 1. Dependency overview

```mermaid
graph LR
  P1[P1 Logging + plot tool] --> C1 & C2 & C5
  C1[C1 Force units] --> C3[C3 Gripper mass]
  C1 --> C6[C6 Remove tare]
  C2[C2 IMU calib] --> S1[S1 Fusion demo]
  C3 --> S1
  C4[C4 TCP] --> S1
  C5[C5 Distance sensor calib] --> S2[S2 Distance + Kalman]
  C4 --> S2
  S1 --> S3[S3 Insert zones vs y]
  C6 --> S3
  S1 --> S4[S4 Regrip]
  S3 --> Y1[Y1 Full cycle baseline]
  S4 --> Y1
  S2 --> Y1
  Y1 --> Y2[Y2 Speed up]
  Y1 --> Y3[Y3 Multiple rods]
  Y1 --> Y4[Y4 Improve search]
```

---

## 2. Prerequisites

| ID | Topic | Why | Done when | Status |
|---|---|---|---|---|
| P1 | **Logging + plot tool** | Every topic needs time-aligned robot + Arduino data. Build once, reuse (first use: C1) | One command records a short run; one script plots it | ✅ done ([notes](P1_logging_tool/README.md)) |

- RTDE link drops (10–17 / 2 min) **won't be fixed** → do **many short runs**; the tool should flag runs with a drop (gap in robot timestamp) so they can be discarded.
- WSL clock runs ~6 % fast → use one clock (robot timestamp) for everything.

---

## 3. Components

Every calibration (C1, C2, C3, C5) reports:

| Item | How |
|---|---|
| **Accuracy** | Mean error vs reference (known weight, gravity, robot position) |
| **Uncertainty** | Noise std at rest + reference uncertainty → combined, with confidence interval (e.g. ±2σ) |
| **Repeatability** | Same measurement repeated ≥ 5 short runs (re-approach each time) → std between runs |
| Plots | Error with error bars; histogram of residuals / noise |

- Repeatability for C3, C5, C6 (one run each): left out of scope (user, 2026-12-05).

| ID | Topic | Method | Pass criterion (proposal) | Plots | Status |
|---|---|---|---|---|---|
| C1 | **Force units** from earlier calibration | Put earlier factor into `F_CAL_FACTOR`; spot-check with a known weight | Known weight within ±2 % | known vs measured | ✅ done, N on Float32 ([notes](C1_force_units/README.md)) |
| C2 | **IMU calibration** (own method, robot moves) | Robot moves 10 cm along tool x, y, z and back (`run.py`); fit IMU = M · robot accel (least squares) → mounting rotation + scale, IMU lag; gauge axis vs IMU +y; correction sign. No bias (user) | IMU vs robot residual RMS < 0.05 m/s² per axis after calibration | robot vs IMU before/after, residuals, lag | ✅ done (3 Hz low-pass): mounting 0.4°, residual 0.02–0.03 m/s², gauge = IMU −y (0.4°), correction sign → `raw + m·a_y` for S1 ([notes](C2_imu_calibration/README.md)) |
| C3 | **Gripper mass** | Gauge axis vertical; with the C6 zero the gauge reads m·g → m = \|raw\| / g, one 10 s reading. Empty, then with rod | Mass known (one reading, user) | force per orientation | ✅ done, gripper 0.336 kg, rod 0.060 kg ([notes](C3_gripper_mass/README.md)) |
| C4 | **Proper TCP** | UR3e. Measure TCP (pendant 4-point method or CAD), set on pendant; update `UR_TYPE` / code defaults (`ur5e` → `ur3e`) | Point TCP at a fixed tip, rotate ±30°: tip moves < 1 mm | photos | ✅ TCP = 250 mm along tool z from flange; recorded only, robot unchanged ([notes](C4_tcp/README.md)) |
| C5 | **Distance sensor calibration** | Robot as ground truth: step known distances, record sensor. Fit linear model, noise std, rate, latency | Error, noise, latency known | sensor vs robot, residuals, noise histogram | ✅ done, validated in S4 robot runs ([notes](C5_distance_sensor/README.md)) |
| C6 | **Remove tare** | Replace `T` / `/force_tare` / `"tare"` steps with fixed calibrated zero + known mass (C1, C3) | Force reads ≈ 0 (\|mean\| < 0.1 N) with no contact, empty and with rod, without tare | force at rest per state | ✅ done, `F_OFFSET` −306973 counts ([notes](C6_remove_tare/README.md)) |

- C1: ⚠️ **redo all force thresholds** (insert zones, stop/contact, `threshold`) after changing the units.
- C1: **HX711 runs at ~10 Hz** (P1, 11.6 samples/s); 80 Hz mode? → needed for stopping distance (Y2).
- Safety re-check (force stop trips, FAULT on lost link) after **force-related changes only**. ✅ Done 2026-12-05 after C1, C3, C6, S1 (`d2809ae`).
- C6 and C3 are calibrated on the **raw** force only; corrected (`raw + m·a_y`, in the bridge) is for the fusion and is checked in S1.

---

## 4. Subsystems

| ID | Topic | Method | Pass criterion | Plots | Status |
|---|---|---|---|---|---|
| S1 | **Sensor fusion demo** (standalone experiment, not in pick/insert) | Free moves along TCP x, y, z, no contact | Raw ≠ corrected along TCP x (gauge axis, corr ≤ 0.5·raw rms); raw ≈ corrected along y, z (peak < 25 % of x raw peak) | raw / corrected / accel vs time, x / y / z move | ✅ pass 3/3 at 100 %; correction in the bridge (`raw + m·a_y`, a_y Butterworth 2 Hz + 40 ms), `/arduino_force_inertia`; gauge axis = **tool x** (C2) → x/y roles swapped; z move added; 100 %: x ✅ (corr/raw 0.11–0.17), y ✅ (< 30 mN), z 43–71 mN (< 25 % of x raw peak, user rule); video (user's drive) + safety re-check ✅ ([notes](S1_fusion_demo/README.md)) |
| S2 | **Distance sensor + Kalman** | Sensor measures rod protrusion on the insertion side (target **25 mm**). Kalman filter fuses sensor + robot y → insertion length | Final protrusion 25 mm ± tolerance (TBD); Kalman estimate less noisy than sensor alone | sensor / robot y / Kalman estimate vs time | ✅ proof of concept on a real Y1 run: Kalman 2.0 mm vs sensor 2.9 mm std; 25 mm protrusion confirmed by photo (user's drive) ([notes](S2_kalman/README.md)) |
| S3 | **Insert zones** (threshold + speed vs y) | Tune `INSERT_ZONES` on the robot, from equal values to per-zone | Inserts without FAULT, N/N tries | force + speed vs y with zone bounds | ✅ zones tuned during S4 ([S4 notes](S4_regrip/README.md#decision--values)); logging, N/N runs, threshold reasoning → Y1 |
| S4 | **Regrip** (find rod end by Δforce) | Move gripper along rod / toward end, detect force step, set rod end position; regrip at fixed offset | End found within ±1 mm, N/N tries | force vs position with detected step | ✅ done: hand-over-hand regrip loop works; end = push < 2 N over first 25 mm (hit step only ≤ 1 N); final push to taught stop; slow face zone fixed the search ([notes](S4_regrip/README.md)) |

---

## 5. Whole system

| ID | Topic | Method | Measure | Status |
|---|---|---|---|---|
| Y1 | **Full cycle baseline** (+ S3/S4 leftovers) | Pick → insert → regrips → final push, current speeds, N = 10. Before: in-process log in `waypoints.py` (force, y, speed, zone → csv; a 2nd RTDE client breaks `main.py`); fix stale zone comments in `main.py`; check `FACE_Y` vs logged contact (0.0695) | Success rate (= S3 + S4 pass), cycle time, protrusion; plots force + speed vs y with zone bounds; threshold margins vs measured peaks (all thresholds, incl. free-move 5/4 N vs S1 noise) | ✅ done: in-process csv log + `tools/plot_cycle.py`; fixes (stall, `EMPTY_BELOW` 0.5 N, robot-y stops, `FACE_Y` 0.086, limits above friction, no slow zone in short regrips) → full cycle DONE 3/3, **208 → 97 s** at 60 % speed; N = 10 dropped for Y3 (user); leftovers → Y2 / Y3 ([notes](Y1_full_cycle/README.md)) |
| Y2 | **Cycle time** (speed up + improve search; Y4 merged) | Cycle time breakdown from the Y1 log; then faster free moves, blend radius, shorter pauses/gripper waits, faster push; faster/fewer search slides (histogram of search offset at success → correct hole/pick poses). Limit: stopping distance = speed × sensor delay (HX711 ~10 Hz) | Cycle time vs success rate; search steps per insert | ✅ full cycle **97 → 78 → 74 s** (21:34, 21:40 DONE, 60 % slider); slides per contact median 6 → 2; face search within −0.2…+0.8 mm of the taught hole (no pose correction needed); idea C, 80 Hz, blends → §7 ([notes](Y2_cycle_time/README.md)) |
| Y3 | **Multiple rods** | Pose list / pattern in `main.py`; **adjust gripper angle** (open/close °) for multi-rod pickups | Rods inserted / tried, total time | ✅ **3/3 rods in one run, 270 s (84–98 s per rod)**; gripper open 50 → 90°; pick +25 mm y, holes −18.5 mm x; rod end by count (regrip 5), not force ([notes](Y3_multiple_rods/README.md)) |
| Y4 | **Improve search** | Histogram of search offset at success → correct hole/pick poses | Fewer search steps per insert | ❌ merged into Y2 |

- Video of each Y run, next to the force plot.

---

## 6. Loose ends

- ✅ Gripper servo pin: D9 works (TODO removed from the sketch).
- ✅ Code defaults `ur5e` → `ur3e` (`start_env.sh`, `view_rtde.launch.py`, README, package descriptions).
- ✅ Sketch: unused corrected field kept (line format), comment fixed (C2/S1).
- ✅ `decisions_and_tests.md` marked superseded.
- ✅ `summary.csv` rebuilt from all run logs (38 runs); `plot_cycle.py` skips run folders without `meta.json`.

---

## 7. Discussion / next steps

Reliability is beyond this project's scope (user); these are the points to discuss and the next steps.

| Topic | Finding | Next step |
|---|---|---|
| **Search reliability** | 7 of 38 logged runs DONE (most others tuning runs or link drops); most contacts clear in 1–2 slides, but some need 10–30 and a few FAULT ("no opening") on fins inside the hole ([Y2](Y2_cycle_time/README.md#search-statistics-all-runs-old-y4)) | UR `forceMode` + spiral search; wiggle about the tip (C4, 250 mm); Y2 idea C; then an N/N series |
| **Rods not straight** | Rods less straight than assumed: the face search found the hole −0.2…+0.8 mm off the taught x/z, varying per rod, so no fixed pose correction helps (Y2 idea H rejected) | Straighter rods, or check / sort them before use; a search that tolerates a bent rod |
| **Gripper stiffness** | The gripper–strain-gauge connection is not rigid: higher forces felt risky, and the flex let the rod tilt and jam more easily | Stiffer mount at the gauge; then retry higher push forces and speeds |
| **Search forces** | Peaks 9.5–11.8 N (Y3), 17 N (Y2 20:41) vs 5–8 N thresholds: no-feed slides aren't force-limited, and the HX711 at ~10 Hz overshoots 1–4 N per sample | Force-limit every slide; HX711 80 Hz mode (C1) |
| **Rod end detection** | Gripped and empty pushes overlap below 1 N → force check fired early; replaced by a fixed regrip count ([S4](S4_regrip/README.md#from-the-run-logs-y1y3-made-afterwards)) | Servo position / current feedback, or sense the rod end directly |
| **Success rate** | Not measured (no N/N series at final settings) | Series of N runs per change |
| **RTDE link drops** | Several runs lost (laptop / USB Ethernet); short runs as workaround | Wired NIC or direct cable |
| **Distance sensor** | HC-SR04 ±2–3 mm, reads long below ~70 mm; Kalman (S2) offline only, 2.9 → 2.0 mm std | Online filter; optical ToF sensor |
| **Cycle time** | 74 s per rod at 60 % slider | Slider 100 %, blends (Y2 G, J) once the search is reliable |
| **Calibration repeatability** | C3, C5, C6 one run each | Repeat ≥ 5 runs if the values are reused |

