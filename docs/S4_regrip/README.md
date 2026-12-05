# S4 — Regrip (push the rod through hand over hand, find the rod end by force)

## Goal

- Push a rod longer than one push stroke (390 mm now; lengths vary) through the hole: insert, release, slide back along the rod, regrip, push again, until the gripper closes behind the rod end; then push the rod's back end to **25 mm sticking out at the back**.
- Rod end found by force: a push that reads **< 2 N over its first 25 mm** closed on nothing (gripped pushes read > 2 N).
- Pass (proposal): full sequence ends at the final stop without a hand stop, N/N tries (N TBD).
- Changed from the first plan (find the end within ±1 mm by a Δforce step, then regrip at an offset): the step from hitting the rod's back end is only ≤ 1 N, so the end is detected as an "empty" push instead.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| Touch-off: push the gripped rod end on a flat face, Δforce step = rod end | Strong step | Not what the regrip needs (hand over hand) | ❌ |
| Slide the half-closed gripper off the rod end, friction drop | No face needed | Weak, noisy friction | ❌ |
| Distance sensor | No contact | Sees the face, not the rod; σ 2 mm | ❌ |
| Δforce step when the empty fingers hit the rod's back end | Uses the gauge | Hit is ≤ 1 N (rod almost through = low friction) | ❌ (measured) |
| **Empty push: peak < 2 N over the first 25 mm** | Gripped pushes > 2 N; known 25 mm into the push; same push continues as the final push | Needs gripped friction > 2 N to the end | ✅ (user) |
| Servo feedback (fully closed = empty) | Yes/no, before pushing | Needs feedback servo or current shunt | fallback |
| Record with `tools/record_run.py` next to `main.py` | Full data | Second RTDE client → `main.py` "robot link lost" | ❌ → forces read by hand (rqt_plot) |
| Final stop: taught y + distance (fingers on the rod end, 25 mm out) | Independent of rod length | Teach once | ✅ |
| Final stop: y_end − rod length | — | Needs rod length per rod | ❌ |
| Back off to 1.5 N after the first hard hit, then search | Rod not jammed for the search | Search reads "force low" after every slide as "in the hole" → pushes hard again | ❌ (tried, removed) |
| **Slow "face" insert zone** (3 mm/s, contact 2 N) around the face | Soft first touch, search works as designed; no code | Needs the face y | ✅ (user) — "worked super well" |

## Setup

- `main.py`: insert, then up to 8 regrips (`REGRIP_BACKS` = 30, 30, then 100 mm; first ones short because the rod sags until it is through the hole), each: open → slide back (linear, normal speed) → close → insert with `empty_check`.
- `waypoints.py`: insert option `"empty_check": {after_mm, below, goal_y, stop_distance}` → final push; step option `"unless_empty"` (skipped after the empty push). Log: `peak … N: rod gripped` / `gripper empty, final push …`, `contact at y=…`, `search offset … at y=…`.
- Commit: _(fill in)_.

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

## Decision / values

| Item | Value |
|---|---|
| `REGRIP_BACKS` | [0.030, 0.030] + [0.100] × 6 m |
| `EMPTY_AFTER_MM`, `EMPTY_BELOW` | 25 mm, 2.0 N |
| `FINAL_STOP_Y`, `FINAL_STOP_DISTANCE` | 0.031 m, 0.020 m (taught; distance below the C5 fit range, y holds if no echo) |
| `FACE_Y` | 0.100 m (estimate: face ~0.006 + tip 95 mm ahead of the grip) |
| Face zone | 0.110 → 0.090: 3 mm/s, contact 2 N, threshold 5 N |
| Zones around it | approach 20 mm/s (4 / 5 N); in the hole 7.5 mm/s (4 / 5 N) |

## Open

- Confirm `FACE_Y` from `contact at y=` → narrow the face zone to 3 mm before / 5 mm after.
- N/N runs for the pass; record which regrip was empty and the final y / distance.
- Short rods: a gripped push near the end may read < 2 N → false "empty" (then servo feedback).
- Pushes shorter than `EMPTY_AFTER_MM` are not checked.
- Insert zones otherwise still to tune in S3.
