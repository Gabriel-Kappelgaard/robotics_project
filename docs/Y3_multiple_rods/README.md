# Y3 — Multiple rods

## Goal

- Pick and insert several rods in one `main.py` run.
- Measure: rods inserted / tried, total time, time per rod.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| Pick poses: list in `main.py`, one taught pose per rod | Any layout | Teach N poses | — |
| **Pick / hole poses: first pose + pitch** (rods 25 mm in y, holes 17.5 mm in x) | Teach one pose each; spacing known (user) | Holder / fin stack must be square to base x/y | ✅ |
| Same hole for every rod | — | Rod 1 sticks out 25 mm → blocks it | ❌ (holes 20 mm apart, user) |
| Gripper open: one narrower angle for pick + regrips | One constant | Less clearance when a regrip slides back | ✅ (user, 90°) |
| Gripper open: separate pick-open angle (G2) | Regrips keep 50° | Firmware + bridge + `waypoints.py` edits | fallback if regrips drag |
| **Loop: `rod_steps(i)` → single-rod sequence per rod, HOME between rods** | No new framework; same proven path per rod | HOME between rods costs a few s | ✅ |
| Rod end: force (`EMPTY_BELOW` 0.5 N) | Any rod length | Gripped late pushes 0.07–0.40 N = empty 0.07–0.21 N → fired 1–2 regrips early (runs 21:53, 22:03) | ❌ (measured) |
| Rod end: lower `EMPTY_BELOW` (0.05 N) | One number | Ranges overlap | ❌ |
| **Rod end: fixed count** (`FINAL_REGRIP` 5 = always the final push) | No code change (`empty_check` below 0 / 1000 N); deterministic | Same rod length + grip point needed | ✅ (user) |
| Hole poses: measured x/z list per hole | Fits the offset + tilt | Hard-coded from logs | ❌ (user: keep the spacing) |
| Rod end: servo feedback | Real "closed on nothing" | Hardware | fallback |
| `waypoints.py`: gripper close clears the "empty" flag | Rods 2–3 do their regrips (else skipped after rod 1's final push) | 2-line change | ✅ (needed) |

## Setup

- Photo of the rod setup: TODO (`media/`).
- 3 rods, 25 mm apart in +y (away from the fin stack); 3 holes, 18.5 mm apart in code (measured ~17.8, see Results) in −x base_link (away from the robot base). Rod i → hole i.
- `main.py` Y3 block: `RODS` (subset, e.g. `[1]`), `ROD_PITCH_Y` 0.025, `HOLE_PITCH_X` −0.0185, `rod_steps(i)`; step names `rod <n>: …`.

| Rod | Pick x, y (m) | Hole x (m) |
|---|---|---|
| 1 | −0.342, 0.247 | −0.369 |
| 2 | −0.342, 0.272 | −0.3875 |
| 3 | −0.342, 0.297 | −0.406 |

- `ALIGN_HOLE` x −0.3696 → −0.369 (outside this session; matches the +0.6 mm insert-end offset).
- Commit: see git log ("Y3: …").

## Method

1. Bridge running; rods in the holder. First run `RODS = [1]` (rod 2 only) to check the shifted poses, hand on the stop.
2. Then `RODS = [0, 1, 2]`: `python3 main.py y3`.
3. Rods inserted / tried, total time, time per rod (from `rod <n>:` step names in `ticks.csv`).

## Results

**Run 22:23 (`20261205-222337_y3`): 3/3 rods in, DONE, 270 s (84 / 89 / 98 s per rod), no hand help, no force stops.**

| Rod | Total | Insert (searches, peak) | Regrips 1–2 | Regrips 3–4 | Final push (regrip 5) end y |
|---|---|---|---|---|---|
| 1 | 84 s | 21 s (3, 11.8 N) | 21 s / 10 s | 4 s each | 0.0453 m (stop 0.046) |
| 2 | 89 s | 17 s (2, 8.4 N) | 9 s / 32 s | 4 s each | 0.0456 m |
| 3 | 98 s | 44 s (15, 9.5 N) | 16 s / 8 s | 4 s each | 0.0451 m, distance 24.8 mm |

![cycle](plots/20261205-222337_y3_cycle.png)

- Video of this run: recorded, stored separately (user's cloud storage, not in the repo).

- Time goes to the searches: first insert + regrips 1–2 (122 search offsets, 49 contacts); regrips 3–5 are 4 s each.
- Hole ends (x): aims −0.369 / −0.3875 / −0.406, ended −0.3686 / −0.3873 / −0.4065 (within 0.5 mm); rod 3 still needed 15 searches at the face.

Earlier runs:


| Item | Result |
|---|---|
| Run 22:03 (18 mm pitch) | 3/3 rods in, ~6 min; rod 3 hole found by hand (search held 5–7.5 N at the face, no feed) |
| Run 22:15 (18.5 mm, `FINAL_REGRIP` 5) | 3/3 rods in (user); log cut at 215 s (laptop asleep, no events/meta). Rod 1 85 s, final push to y 0.0456 ✅; rod 2 insert 72 s, 20 searches, 11.7 N |
| Insert end x (all runs) | hole 1 −0.3688…−0.3694, hole 2 −0.3868 / −0.3872, hole 3 −0.4045 (by hand): ~0.7 mm +x of aim, pitch ~17.8 mm, z +0.4 mm per hole |
| Empty check, real empty (single rod, 3 runs) | regrip 5 each time |
| Empty check, Y3 runs | regrip 3–4 = early (false) |
| Gripper open angle (stepped live with `gripper_test.ino`: 80, 100, 90°) | 90° works (user) |

## Decision / values

| Item | Value |
|---|---|
| `GRIPPER_OPEN_DEG` (`force_sensor.ino`) | 50 → **90°** (pick and regrips) |
| `GRIPPER_CLOSE_DEG` | 115° (unchanged) |
| `FINAL_REGRIP` (Y3 block) | 5: regrips 1–4 always push, 5 = final push; replaces `EMPTY_BELOW` for Y3 |
| `HOLE_PITCH_X` | −0.020 → −0.0175 (measured) → −0.018 → **−0.0185** (user, hole 3 aimed too close to the base) |
| `ABOVE_HOLE` z | 0.241 → **0.220** m, all rods (user): rod 3 (x −0.409) unreachable at ≥ 0.23 (IK) |

- Flashed 2026-12-05; Y2 runs after this use 90° open (user: keep it for the last speed test).

## Open

- Searches (first insert + regrips 1–2) are most of the 90 s per rod → Y2 search work applies per rod.
- Photo of the rod setup (`media/`).
- Keep the laptop awake during runs (log lost at sleep).
- Face search holds 5–7.5 N with no feed (Y2 search settings).

- Watch pick drag ("up from pick", Y1 0.5–3.4 N vs `THRESHOLD` 5 N) and regrip slide-back with the narrower opening.
