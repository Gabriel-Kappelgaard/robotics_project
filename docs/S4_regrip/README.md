# S4 — Regrip (push the rod through hand over hand, find the rod end by force)

## Goal

- Push a rod longer than one push stroke (390 mm now; lengths vary) through the hole: insert, release, slide back along the rod, regrip, push again, until the gripper closes behind the rod end; then push the rod's back end to **25 mm sticking out at the back**.
- Rod end found by force: a push that reads **< 1.5 N over its first 25 mm** closed on nothing (gripped pushes read > 2 N).
- Pass (proposal): full sequence ends at the final stop without a hand stop, N/N tries (N TBD).
- Changed from the first plan (find the end within ±1 mm by a Δforce step, then regrip at an offset): the step from hitting the rod's back end is only ≤ 1 N, so the end is detected as an "empty" push instead.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| Touch-off: push the gripped rod end on a flat face, Δforce step = rod end | Strong step | Not what the regrip needs (hand over hand) | ❌ |
| Slide the half-closed gripper off the rod end, friction drop | No face needed | Weak, noisy friction | ❌ |
| Distance sensor | No contact | Sees the face, not the rod; σ 2 mm | ❌ |
| Δforce step when the empty fingers hit the rod's back end | Uses the gauge | Hit is ≤ 1 N (rod almost through = low friction) | ❌ (measured) |
| **Empty push: peak < `EMPTY_BELOW` (2 → 1.5 N, user) over the first 25 mm** | Gripped pushes > 2 N; known 25 mm into the push; same push continues as the final push | Needs gripped friction > 2 N to the end | ✅ (user) |
| Servo feedback (fully closed = empty) | Yes/no, before pushing | Needs feedback servo or current shunt | fallback |
| Record with `tools/record_run.py` next to `main.py` | Full data | Second RTDE client → `main.py` "robot link lost" | ❌ → forces read by hand (rqt_plot) |
| Final stop: taught y + distance (fingers on the rod end, 25 mm out) | Independent of rod length | Teach once | ✅ |
| Final stop: y_end − rod length | — | Needs rod length per rod | ❌ |
| Back off to 1.5 N after the first hard hit, then search | Rod not jammed for the search | Search reads "force low" after every slide as "in the hole" → pushes hard again | ❌ (tried, removed) |
| **Slow "face" insert zone** (3 mm/s, contact 2 N) around the face | Soft first touch, search works as designed; no code | Needs the face y | ✅ (user) — "worked super well" |
| Regrips on `INSERT_ZONES` | One zone list | Face zone (contact 2 N) retriggers on every regrip; gripped pushes read 2.5–3 N | ❌ |
| **Own zones for regrips**: long (100 mm) = one zone, 30 mm/s, 6 / 8 N; short = `INSERT_ZONES` copy | Rod already through → higher force OK, no slow zone | More zone lists | ✅ (user) |
| **Per-zone search grid** (`search_step_mm`, `search_max_mm`): fine inside the hole | Rod in the hole can't slide 1 mm sideways → got stuck; fine steps free it | Zone keys optional | ✅ (user) |
| Wiggle: yaw + pitch about the real tip (C4, 250 mm) inside the hole | Rotations free a jammed rod | New motion code | later (if fine steps not enough) |
| UR built-in F/T sensor + `forceMode` (press + spiral) | Standard UR peg-in-hole, library | Big change | later (Y4) |

## Setup

- `main.py`: insert, then up to 8 regrips (`REGRIP_BACKS` = 20, 35, then 6 × 100 mm; first ones short because the rod sags until it is through the hole), each: open → slide back (linear, normal speed) → close → insert with `empty_check`.
- `waypoints.py`: insert option `"empty_check": {after_mm, below, goal_y, stop_distance}` → final push; step option `"unless_empty"` (skipped after the empty push); zone keys `search_step_mm` / `search_max_mm`; `SETTLE_SECONDS` 0.3 → 0.1 s. Log: `peak … N: rod gripped` / `gripper empty, final push …`, `contact at y=…`, `search offset … at y=…`.
- Commits: `8428ebf` (loop, empty check, face zone), the commit after it (regrip zones, fine search, final stop +15 mm).

## Method

1. Rod at the pick pose, bridge running: `python3 main.py`.
2. Watch `/arduino_force` (`ros2 run rqt_plot rqt_plot /arduino_force/data`) and the log.

## Results (2026-12-05, by hand from rqt_plot / log)

| Push | Force |
|---|---|
| First insert, first contact | ~7.5 N peak (before the face zone) |
| First regrip push | 7.5 N at the start, up to 10 N |
| Later regrips (rod through the hole) | 2.5–3 N steady |
| Empty push (fingers hit the rod's back end) | ≤ 1 N |

- One regrip (75 mm), then the loop: works on the robot.
- Hard first hit (7.5–10 N, over the 5 N threshold: 10 Hz sensor at 10–20 mm/s) jammed the rod → search failed. Slow face zone fixed it.
- First contact logged at y = 0.0695 (TCP y from the robot encoders, `getActualTCPPose`, read when the force sample arrives) → `FACE_Y` 0.100 estimate was off; user set 0.080.
- Search found the hole but got stuck inside (±1 mm slides with the rod in the hole). Fine grid inside the hole + settle 0.1 s: works (user).
- Full loop with the final push: works; final stop moved 15 mm further out (user).

### From the run logs (Y1–Y3, made afterwards)

- Script: [plot_regrip.py](plot_regrip.py) (reads `docs/Y1_full_cycle/data/*/`).

![regrip pushes](plots/regrip_pushes_214038.png)

- Run 21:40: gripped pushes rise to 1–7 N; the empty push (regrip 5) stays < 0.5 N over the first 25 mm. But regrips 3–4 also read only 0.6–0.8 N there: the rod slides easily once it is through.

![empty check peaks](plots/empty_check_peaks.png)

- All runs: gripped 0.05–9.9 N (median 2.7), empty 0.07–0.38 N, and 5 "false empty" (still gripped, 0.07–0.40 N, Y3 runs 21:53 / 22:03).
- **Gripped and empty overlap below 1 N → the force check can't tell them apart reliably.** Y3 replaced it with a fixed regrip count (`FINAL_REGRIP` 5); see [Y3](../Y3_multiple_rods/README.md).

## Decision / values

| Item | Value |
|---|---|
| `REGRIP_BACKS` | [0.020, 0.035] + [0.100] × 6 m |
| `EMPTY_AFTER_MM`, `EMPTY_BELOW` | 25 mm, 1.5 N |
| `FINAL_STOP_Y`, `FINAL_STOP_DISTANCE` | 0.046 m, 0.035 m (taught 0.031 / 0.020, +15 mm out, user) |
| `FACE_Y` | 0.080 m (user, from the logged contact) |
| `ALIGN_HOLE` y | 0.100 m |
| `SETTLE_SECONDS` | 0.1 s |
| Search grid | face: 0.25 mm / ±1 mm; inside the hole (`SEARCH_IN_*`): 0.25 mm / ±0.5 mm (user, after trying 0.1 / ±0.3) |

Insert zones (first insert; regrips 1–2 = same with the inside grid everywhere):

| Zone | y | Speed | Contact / threshold | Grid |
|---|---|---|---|---|
| approach | → 0.090 | 20 mm/s | 4 / 5 N | face |
| face + entry | 0.090 → 0.070 | 3 mm/s | 2 / 5 N | face |
| in the hole (+ final push) | 0.070 → 0.053 | 20 mm/s | 3 / 4 N | inside |

Regrips 3–8 (`REGRIP_ZONES`): one zone, 30 mm/s, contact 6 N, threshold 8 N, inside grid.

## Open

- N/N runs: not done (user: reliability beyond this project's scope). Which regrip was empty and the final y / distance per run: `docs/Y1_full_cycle/data/summary.csv`.
- Rod end by force failed (overlap above); a fixed count needs equal rod lengths. Next step: servo feedback or a second sensor (see [test plan §7](../test_plan.md#7-discussion--next-steps)).
- Insert zones: tuned here, closed via S3 / Y1 / Y2.
