# Y1 — Full cycle baseline (+ S3 / S4 leftovers)

## Goal

- Baseline of the full cycle (pick → insert → regrips → final push) at the current speeds, N = 10.
- Measure: success rate (= S3 + S4 pass), cycle time, protrusion; force + speed vs y with zone bounds; threshold margins vs measured peaks.
- Pass (proposal): 10/10 runs end DONE (no FAULT, no hand stop).

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| `tools/record_run.py` next to `main.py` | Exists (P1), 500 Hz robot data | 2nd RTDE client → `main.py` "robot link lost" | ❌ |
| rosbag2 of the topics | Standard | No TCP pose / speed, no step / zone | ❌ |
| **Log inside `waypoints.py`, one row per control tick (20 ms)** | Data it already has, incl. step, state, zone, search; one clock (robot) | 50 Hz, not 500 Hz | ✅ |
| One row per force sample | Exact sample times | Misses motion between 10 Hz samples | ❌ (`force_age` marks new samples) |
| Write in a thread / row by row | Survives a hard kill | More code | ❌ — buffer in memory, write once at the end (DONE, FAULT, Ctrl+C) |
| Log lines as events (`_log` wraps the logger) | Every contact / search / empty check / stop / FAULT, no extra code | — | ✅ |

## Setup

- Robot speed slider (pendant): **60 %** for all Y1 runs so far (2026-12-05).
- Code: `waypoints.py` (`log_dir`, `log_label`, `_log_row`, `save_log`), `main.py` (`LOG_DIR`, label from the command line), [`tools/plot_cycle.py`](../../tools/plot_cycle.py).
- Run folder `data/<YYYYmmdd-HHMMSS>_<label>/`:

| File | Content |
|---|---|
| `ticks.csv` | `t` (robot s), `host_t`, `step`, `step_name`, `state`, `x y z` (base_link m), `vx vy vz` (m/s), `force`, `force_raw` (N), `force_age` (s), `distance` (m), `distance_raw` (µs), `distance_age` (s), `zone`, `threshold`, `contact`, `search`, `peak` (insert only) |
| `events.csv` | `t`, `host_t`, `step`, `step_name`, `level`, `text` (every log line) |
| `meta.json` | label, start / end, `end_state` (DONE / FAULT / stopped), git commit, settings, steps incl. zones |

- Add a column: one line in `_log_row()`. S2 uses `distance_raw` + `distance_age` (requested).

## Usage

| Do | Command |
|---|---|
| Run + log | `python3 main.py <label>` (no label → `run`) |
| Plot + summary | `python3 tools/plot_cycle.py docs/Y1_full_cycle/data/*` → `cycle.png` per run, `data/summary.csv` |
| Own analysis | `sys.path.insert(0, "tools"); from plot_cycle import load_cycle` |

- `cycle.png`: one panel per insert step, force (dots = new samples) + raw, threshold / contact, |vy|, vs y; dashed = zone bounds.
- `summary.csv`: end state, cycle time, which regrip was empty, final y / distance, contacts, search offsets, force stops, peak per insert, RTDE pauses, FAULT text.

## Method

1. Logging check: one run, check `cycle.png` and the events. ✅ (19:06 log lost, fixed; logs since 20:00)
2. `FACE_Y` (0.080, slow zone 0.090 → 0.070) vs the logged first contact (S4: 0.0695). ✅ 0.086 (ROS logs, 11 runs)
3. N = 10 full runs, video. ❌ → 3 rods in one run (Y3, user)
4. Threshold margins: every threshold vs the measured peaks (incl. free-move `THRESHOLD` 5 N / `CONTACT_THRESHOLD` 4 N vs S1 noise). ✅ table in Results (`CONTACT_THRESHOLD` unused: every insert has zones)

## Results

### Summary (Y1 done, 2026-12-05)

- Full cycle works: last 3 runs DONE (20:00, 20:13, 20:23), cycle **208 → 107 → 97 s** at 60 % speed. N = 10 dropped: next is 3 rods in one run (Y3, user).
- Time in the 20:23 run: push 35 s, search slides 23 s + settle 3 s, free moves 20 s, pauses 16 s (gripper 1 s × 11).

| Threshold | Value | Measured (20:13 / 20:23) | Margin |
|---|---|---|---|
| Free-move `THRESHOLD` | 5 N | ≤ 0.09 N, but **3.35 N at "up from pick"** (rod dragging in the pick fixture; 0.91 / 0.46 N earlier) | 1.5× at the pick ⚠️, else 50× |
| Approach zone | 4 / 5 N | ~0 N | ok |
| Slow face zone (first insert) | 2 / 5 N | 0.7–0.9 N steady, face 2.05–2.17 N | works as meant |
| In the hole (insert + short regrips) | 4 / 5.5 N | steady up to 3.0–3.4 N, contacts 4.0–4.5 N | 0.6 N ⚠️ (friction contacts) |
| Long regrips | 8 / 10 N | steady up to 7.5–7.6 N, peak 7.96 N | 0.4 N ⚠️ |
| `EMPTY_BELOW` | 0.5 N | empty 0.24 N; gripped ≥ 1.26 N | ok |

### Speed changes log (choice → measured effect)

One row per change, newest last; each run compared with the one before. **All runs at pendant speed slider 60 %** (cycle times scale with it). Times from `summary.csv` / the per-insert tables below.

| # | Change (`main.py` unless noted) | Why | Run | Cycle | Search offsets (time) | Effect |
|---|---|---|---|---|---|---|
| 0 | Baseline: S4 settings (distance stop on, `EMPTY_BELOW` 1.5 N, hole 3 / 4 N, long regrips 6 / 8 N, short regrips = insert zones) | — | 19:06 (ROS log) | ~110 s (+32 s stall) | 59 | Final push one regrip early; pushes stopped 5–16 mm short |
| 1 | Skipped steps don't wait for low force (`waypoints.py`); `EMPTY_BELOW` 0.5 N; distance stops off (robot y); `FACE_Y` 0.086; short-regrip slow-zone contact 3 N | Stall, false empty, early stops | 20:00 | 208 s | 169 (127 s, 61 %) | DONE. Pushes now reach y 0.053, where friction is highest (up to 6 N) → friction crosses the contact limits → searches; regrip 2 unchanged (36 s) |
| 2 | Contact / threshold above the measured friction: hole 3 / 4 → 4 / 5.5 N, long regrips 6 / 8 → 8 / 10 N | Searches were friction, not obstacles | 20:13 | **107 s** | 32 (27.5 s) | Regrips 3–4: 52 / 19 → 6 / 6 s, no search. Left: short regrips' slow zone (~21 s), end of the first insert (6.5 s). Regrip 3 friction 7.5 N vs contact 8 (thin) |
| 3 | Short regrips: one zone ("in the hole": 20 mm/s, 4 / 5.5 N, fine grid), no slow zone | Rod already in the hole: no soft first touch needed | 20:23 | **97 s** | 32 (25.7 s) | Regrip 2: 21.2 → 11.6 s, regrip 1: 12.8 → 11.8 s. Searches left: 4 N contact vs 3.0–3.4 N friction at the end of the short regrips / first insert, ~6 slides each |

### Run 2026-12-05 20:13 (limits raised; [data](data/20261205-201337_log_check/))

- **DONE, 107 s** (was 208 s). Search offsets 32 (was 169). Empty at regrip 5 (0.24 N; regrip 4 gripped at 1.26 N). Final y 0.0457. 20:13:10 run: FAULT link lost at start → discarded.

![run 20:13](plots/run_201337_cycle.png)

| Insert | Time (20:00 → 20:13) | Searching | Steady \|F\| | Contact / threshold |
|---|---|---|---|---|
| First insert | 38.9 → 19.8 s | 6.5 s | 0.6–2.7 N | 2 (slow) / 4 → 5.5 N |
| Regrip 1 | 18.4 → 12.8 s | 10.3 s | 1.1–2.5 N | 3 (slow) / 4 N |
| Regrip 2 | 36.0 → 21.2 s | 10.7 s | 2.0–2.8 N | 3 (slow) / 4 N |
| Regrip 3 | 51.6 → **5.7 s** | 0 | 0.4 → **7.5 N** (rises with depth) | 8 / 10 N |
| Regrip 4 | 18.7 → **5.7 s** | 0 | 0.2 → 6.3 N | 8 / 10 N |
| Final push | 6.1 s | 0 | ≤ 0.9 N | 8 / 10 N |
| Other steps (moves, gripper) | 35.3 s | | | |

- Remaining searching (27.5 s) is in the short regrips' slow zone (friction 2.0–2.8 N vs contact 3 N) and the last mm of the first insert.
- ⚠️ Regrip 3 steady friction reached 7.5 N vs contact 8 N (20:00 run: 5.9 N) → thin margin; watch in the N = 10 runs.
- Free moves (threshold margins, item 4): max \|F\| 0.91 / 0.46 N in the two DONE runs vs `THRESHOLD` 5 N → 5× margin, keep.

### Next options

| Idea | Effect | Chosen? |
|---|---|---|
| Short regrips without the slow zone (one zone like "in the hole": 20 mm/s, 4 / 5.5 N) | Rod already in the hole, so the soft first touch isn't needed; saves the 3 mm/s stretch (~6 s) + its searches (~20 s) | ✅ (user) |
| `SHORT_REGRIP_CONTACT` 3 → 4 N only | Fewer friction contacts, keeps 3 mm/s | ❌ (slow zone dropped instead) |
| Start N = 10 runs as is | Baseline now | after the above |

### Run 2026-12-05 20:00 (after the fixes; [data](data/20261205-200030_log_check/))

- **DONE**, 208 s. Empty check right at regrip 5 (0.38 N; gripped pushes 2.95–6.36 N). Final push stopped by y at 0.0456 (distance 24.8 mm). No stall, csv log written. First contact 0.0856 (slow zone). One RTDE pause.
- 19:59 run: FAULT (link lost) at step 1 → discarded.

![run 20:00](plots/run_200030_cycle.png)
- Push force rises with how far the rod is through (regrips 3–4: 0 → 5–6 N over the first ~50 mm, then flat), most likely the overhang on the far side tilting the rod in the hole. Every "contact" in regrips 2–4 is this friction crossing the contact limit, not an obstacle.

| Insert | Time | Searching | Steady \|F\| while pushing | Contact limit |
|---|---|---|---|---|
| First insert | 38.9 s | 25.4 s | 0.7–2.8 N (2.8 near 0.053) | 2 / 3 N |
| Regrip 1 | 18.4 s | 15.8 s | 1.2–2.4 N | 3 N |
| Regrip 2 | 36.0 s | 26.5 s | 2.0–2.9 N | 3 N |
| Regrip 3 | 51.6 s | **46.0 s** | 5.2–5.9 N | 6 N |
| Regrip 4 | 18.7 s | 13.0 s | 4.9–5.9 N | 6 N |
| Final push | 6.1 s | 0 | ≤ 1.1 N | 6 N |
| **Total** | 208 s | **127 s (61 %)** | | |

- Pushing to 0.053 (robot y) instead of ~0.065 (old distance stop) reaches the high-friction part → more searches than the 19:06 run (~110 s without its stall).

### Search on friction: options

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Raise the limits above the measured friction**: `REGRIP_ZONES` contact 6 → 8, threshold 8 → 10 N; hole zone (insert + short regrips) contact 3 → 4, threshold 4 → 5.5 N | Constants only; rod already through on long regrips, so a search can't help there | Higher push force on rod / gripper (10.8 N peak seen today, no damage) — max safe force is the user's call | ✅ (user) |
| No search on long regrips at all (push, force stop at threshold only) | Rod through both sides can't be misaligned | Code change; same limits question | alternative |
| Contact = rise over a running baseline (Δ in the last few mm) | Follows rising friction | Today's Δ (friction 0.2–1.5 N, face 1.2 N) overlap → needs more runs | later |
| Support the rod overhang / reduce friction | Fixes the cause | Mechanical | later |

### Run 2026-12-05 19:06 (first full run with the logger)

- csv log lost: the run ended in FAULT (link lost); the log was saved only after the RTDE shutdown, which most likely hung on the dead link (no "log written" line) → process stopped by hand. (Inferred, to confirm.) Analysed from the ROS console logs (`data/ros_logs/`, all of today's runs) with [`ros_log_analysis.py`](ros_log_analysis.py).
- Logger timing (19:02 run, csv): tick median 20.0 ms, p99 23 ms, no robot timestamp gaps → **logging doesn't slow the loop**.

![empty check and first contact](plots/ros_logs_empty_check_and_contact.png)
- Left: gripped pushes read 1.04–8.7 N, falling from push to push as the rod gets through (3.88 → 1.59 → 1.04 in the 19:06 run). The one known empty push read **0.06 N**. 1.5 N cuts through the gripped ones.
- Right: first insert contact at **85.0–86.7 mm in 8/11 runs**, 66.5 and 72.0 once each (S4's 69.5 was one of the rare ones). Inside the slow zone (90 → 70), not at `FACE_Y` 80.

| Step (19:06 run) | Time |
|---|---|
| Whole run (connect → FAULT) | 142 s |
| Wait after the final push (stall) | **31.9 s** |
| Regrip 2 insert (back 35 mm) | **36.2 s**: contact 2 N in the slow zone hit by rod friction (2.0–2.3 N) every 2–3 mm → 6 searches, 6–8 offsets each |
| First insert | 12.8 s |
| Regrips 3–5 inserts | 12.6, 6.7, 6.4 s |

| Problem | Cause | Fix |
|---|---|---|
| Robot stood still ~32 s near the end | Skipped regrip steps ("unless_empty") are only skipped in `_start_step`, but a skipped *move* first waited in WAIT for the force to be low for 1 s. The final push ended pressing at ~6 N (release skipped, so the fingers stayed closed on the rod) → waited until it relaxed. Old S4 code, not the logger; it shows up only when the final push ends pressed. | ✅ done: skipped steps don't wait for low force (`_tick` WAIT) |
| Final push one regrip too early | Regrip 5 peak 1.04 N < `EMPTY_BELOW` 1.5 N, rod still gripped (user). Then the "final" push pushed the rod (6 N contact at y 0.073), not its end | ✅ `EMPTY_BELOW` 0.5 N (user) |
| csv log lost | Saved after the RTDE shutdown, which can hang on a dead link | ✅ done: log saved before the shutdown (Ctrl+C: stop the robot first) |
| Pushes end 5–16 mm short | 31 of 32 insert/regrip pushes "stopped by distance" at ~30 mm reading while y = 0.058–0.069 (never at 0.053); readings < 70 mm are outside the C5 fit. All day, before the logger too. Regrip backs are measured from `INSERT_STOP_Y`, so regrip 1 (20 mm) really moved back only ~8 mm | ✅ done: robot y only (both sensor stops off) |

### Distance stop: options

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Robot y only: `INSERT_STOP_DISTANCE` and `FINAL_STOP_DISTANCE` = −1** | Robot y is precise; regrip backs become their real size; final push: fingers on the rod end, so y alone sets the protrusion (19:06 run: final stop by distance at 32.6 mm, y 0.067, 21 mm short of 0.046) | Sensor back only with S2 | ✅ (user: "fix this") |
| Re-teach `INSERT_STOP_DISTANCE` at y 0.053 | Keeps both stops | Below 70 mm the reading barely follows y (~30 mm at 0.058–0.069, 26.9 mm at 0.031) → no reliable value | ❌ |
| Sensor stop on the final push only | Same as the first row (already separate: `FINAL_STOP_DISTANCE`) | — | = first row |
| Wait for S2 (Kalman y + distance) | Proper fix | Not ready | later |

### Empty check: options

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **`EMPTY_BELOW` 1.5 → 0.5 N** ✅ (user) | One constant. Gripped ≥ 1.04 N (2× margin), true empty 0.06 N. Wrong "gripped" costs one extra regrip (~15 s); wrong "empty" fails the run | An empty push that hits the rod end in its first 25 mm (≤ 1 N, S4) → one extra regrip | proposal |
| Mean force over the window instead of the peak | Gripped = steady friction, empty = ~0 + short hit | Needs the csv data to check first | after N runs (data) |
| Relative: below X % of the previous push's peak | Follows the falling friction | Previous push may have had a 6 N contact; more logic | ❌ |
| Gripper servo feedback / current (closed = empty) | Direct yes/no | Hardware | fallback (as in S4) |

### Other options seen in the data (Y1 / Y2)

| Idea | Effect | Chosen? |
|---|---|---|
| `SHORT_REGRIP_ZONES`: contact 2 → 3 N in the slow zone (rod already in the hole) | Fewer friction "contacts" in regrip 2 (36 s now; gain to measure) | ✅ 3 N, then replaced: no slow zone for short regrips (speed log #3) |
| `FACE_Y` 0.080 → 0.086, slow zone 0.096 → 0.076 | Slow zone centred on the real contact | ❌ 72 mm case would hit in the fast zone |
| **`FACE_Y` 0.086, slow zone 0.091 → 0.070** (`FACE_BEFORE` 5, `FACE_AFTER` 16 mm) | Constant = measured; zone starts 4 mm before the cluster, still covers 72 mm; ~ the old zone (0.090 → 0.070) | ✅ |

## Decision / values

- `main.py` zone comments fixed: y 0.100 → 0.053; "TODO tune" removed (tuned in S4).
| Value | Old | New |
|---|---|---|
| `EMPTY_BELOW` | 1.5 N | 0.5 N (user) |
| `INSERT_STOP_DISTANCE`, `FINAL_STOP_DISTANCE` | 0.031, 0.035 m | −1 (off; robot y 0.053 / 0.046) |
| `FACE_Y`, `FACE_BEFORE`, `FACE_AFTER` | 0.080, 0.010, 0.010 m | 0.086, 0.005, 0.016 m (slow zone 0.091 → 0.070) |
| `SHORT_REGRIP_ZONES` (regrips 1–2) | `INSERT_ZONES` copy (slow zone 2 N), then slow-zone contact 3 N | one zone = "in the hole" (20 mm/s, 4 / 5.5 N, fine grid) |
| Hole zone (insert, short regrips) contact / threshold | 3 / 4 N | 4 / 5.5 N |
| `REGRIP_ZONES` contact / threshold | 6 / 8 N | 8 / 10 N |

- `waypoints.py`: skipped steps don't wait for low force; log saved before the RTDE shutdown; logger fixes (zones key, rclpy one severity per line, a log error can't stop the run).

## Open (→ Y2 / Y3)

| Item | Data | Where |
|---|---|---|
| Search slides 0.83 s each for 0.23 mm (26 × = 22 s) | `SHIFT_SPEED` 10 mm/s should take ~0.1 s → likely the ±0.5° wrist turn per slide; try `SEARCH_ROT_DEG` 0 or a faster slide | Y2 |
| Friction "contacts" in the hole zone (4 N vs 3.0–3.4 N steady) | ~6 slides each, ~5 per run | Y2 |
| Long-regrip friction 7.6 N vs contact 8 N | rises with how far the rod is through (overhang) | Y2 / mechanical |
| Pick drag 3.35 N vs `THRESHOLD` 5 N at "up from pick" | varies 0.5–3.4 N | Y3 (pick fixture, gripper angle) |
| Gripper waits 1 s × 11 = 11 s | `GRIPPER_TIME` | Y2 |

- A hard kill (SIGKILL, power) loses that run's log.
