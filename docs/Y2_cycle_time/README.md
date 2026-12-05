# Y2 — Cycle time (speed up + improve search; old Y4 merged in)

## Goal

- Shorter full cycle without losing success: start **97 s at 60 % slider** (Y1, 3/3 DONE).
- Measure: cycle time vs success rate, search slides per insert. Many short runs (RTDE drops), one log per run.
- Pass (proposal): ≤ 60 s at the same slider, 3/3 DONE.

## Breakdown (Y1 logs, before any change)

![breakdown](plots/breakdown.png)

`python3 docs/Y2_cycle_time/breakdown.py <run dirs>` (time per tick state, from `ticks.csv`)

| Category (20:23 run) | s | Where |
|---|---|---|
| Push | 35.0 | first insert 13.3 (**slow face zone 10.9**: 21 mm at 3 mm/s × 0.6), short regrips 4.6, long regrips 3 × 5.7 (100 mm at 30 mm/s × 0.6) |
| Search slides | 23.0 | 26 slides, **0.83 s each** for ~0.3 mm |
| Search settle | 2.7 | 0.1 s × 26 |
| Gripper | 13.7 | 1.0 s + tick × 11 |
| Joint moves | 11.4 | above place 4.8, home 4.8, above pick 2.2 |
| Linear moves | 8.2 | regrip backs 0.8–1.8, pick down / up, up from place |
| Pauses / waits | 3.4 | `PAUSE_AFTER_MOVE` 0.1 s, waits |

- Slide time vs wrist turn: first slide of a search (turn 0 → 0.5°) **0.48 s**, every later one (−0.5 → +0.5°, 1°) **0.83 s**, same ~0.3 mm path → the turn sets the time, not the 10 mm/s slide.
- Where the slides are (20:23): face contact 2 slides; the other 24 are friction "contacts" in the hole zone (4.0–4.25 N vs 3.0–3.4 N steady): first insert at y 0.0565 (15), regrip 1 (7), regrip 2 (4 + 10). 20:13 run: same pattern.
- Old Y4 (pose correction): the face is found after **2 slides** (x +0.2, z +0.2 mm) in both runs → correcting `ALIGN_HOLE` saves ~1 s. Nearly all search time is friction, not misalignment.
- Slider 60 % scales every robot motion (push, slides, moves); gripper waits / settle / pauses don't scale.

## Ideas considered (proposal, to agree)

| # | Idea | Saving (est.) | Risk | Kind |
|---|---|---|---|---|
| A | `SEARCH_ROT_DEG` 0.5 → 0 | ~15 s (slides 0.83 → ~0.2 s) | Low: the fine grid (S4) freed the rod; turn added with it, never tested alone | constant |
| B | Hole zone contact 4 → 5 N, threshold 5.5 → 6.5 N (insert + short regrips) | ~5 s after A (~20 s without A) | Force ↑ 1 N on rod / gripper → safety re-check | constant |
| B2 | Alt. to B: no search past the face (rod already in the hole → only friction); stop at threshold only | same as B | Code change; a real jam stops instead of searching | code |
| C | Leave the slow face zone once the face search has cleared (+ a few mm) | ~8 s (slow zone 10.9 s → ~2 s) | Code change (small); rod must really be in the hole | code |
| C2 | Alt. to C: slow zone 3 → 5 mm/s | ~4 s | Harder first touch (stop distance ×1.7; S4 jam was at 10–20 mm/s) | ❌ (user: a hard touch bends the gripper → search can't find the hole) |
| D | `GRIPPER_TIME` 1.0 → 0.6 s | ~4.5 s | Push / slide back before the fingers are closed / open → watch once | constant |
| E | `JOINT_ACC` 1 → 2 rad/s², `LINEAR_ACC` 0.6 → 1.2 m/s² | ~5 s (short moves are accel-limited) | Rod swings / slips in the gripper on carry moves | constant |
| F | Long-regrip push 30 → 45 mm/s | ~5.5 s | Friction 7.6 N vs 8 N contact already thin; stop distance ↑ | constant |
| G | Slider 60 → 100 %, zone / slide speeds × 0.6 (contacts unchanged) | free moves −40 % (~8 s) | Same as E, bigger | slider + constants |
| H | Correct `ALIGN_HOLE` by the search offset (old Y4) | ~1 s | ❌ (user: rods aren't straight → face offset varies 0.2–0.8 mm per rod) | constant |
| I | HX711 80 Hz (C1) → shorter stop distance → faster pushes | enables C2 / F | More noise, firmware | later |
| J | `PAUSE_AFTER_MOVE` 0.1 → 0; blend radius | ~1–2 s | Blending needs path moves (code) | skip / later |

- Recommendation: A first (biggest, lowest risk), then D + E, then B (safety re-check), then C. F / G after, if needed. H: record the histogram only; I / J later.
- Expected after A–E: ~97 → ~60 s.

## Setup

- Slider **60 %** for all Y2 runs (user; same as Y1, comparable).
- Logs stay in `docs/Y1_full_cycle/data` (user: same comments); this README names the Y2 runs.

## Method

1. One change (or group) per robot test, 2–3 runs each, compare breakdown + slides per insert.

## Results

### Speed changes log (choice → measured effect)

One row per change, newest last. Slider 60 % unless noted. Before = Y1 20:23 (97.4 s, 26 slides).

| # | Change (`main.py`) | Why | Run | Cycle | Slides (time) | Effect |
|---|---|---|---|---|---|---|
| 1 | A + D + E (user): `SEARCH_ROT_DEG` 0.5 → 0, `GRIPPER_TIME` 1.0 → **0.3 s** (user, not 0.6), `JOINT_ACC` 1 → 2, `LINEAR_ACC` 0.6 → 1.2 | Turn made slides 0.83 s; waits; accel-limited moves | 20:41 | **FAULT** at 31.8 s (first insert) | 56 (slides **0.15 s**, was 0.83) | A works (slides 5× faster). Fault: "no opening within ±0.5 mm" at y 0.0553 (2 mm before the stop), see below |
| 2 | Fixes 1 + 2 + 3 (user): search centre kept inside the hole (`waypoints.py` `_on_contact`, zones with `search_step_mm`); B: hole zone contact 4 → **5 N**, threshold 5.5 → **6.5 N** (insert + short regrips); `SETTLE_SECONDS` 0.1 → 0.2 s (`waypoints.py`) | 20:41 fault: centre drift → jam; 3.5 N friction vs 4 N contact; ~1 HX711 sample per fast slide | 20:47 | **FAULT** at 41 s (first insert) | 80 (0.14 s each) | B failed: force jumped 3.2 → 6.95 N between two samples, past the 5 N contact straight to the 6.5 N threshold → no contact search (see below) |
| 3 | Revert B: hole zone back to 4 / 5.5 N (user) | 20:47 | — | — | — | to run (fixes 1 + 3 kept) |
| 4 | Revert A: `SEARCH_ROT_DEG` 0 → 0.5° (user) | Both runs without the turn jammed in the hole; the turn likely eases the rod | — | — | — | to run, together with #3 (slides back to ~0.83 s) |
| 5 | Threshold while pushing = contact (`waypoints.py` `_on_force` → `_on_contact`; user) | 20:47: a jump past the contact skipped the contact search (coarse grid, no feed, 14–18 N) | 20:51 (#3 + #4 + #5) | link lost at 61 s (first insert, y 0.066) | 50 (0.84 s each) | Going well (user). Face search 30 slides (hole found at x +0.8, z +0.8 mm; was +0.2 / +0.2); a 6.19 N jump handled as a contact, centre kept ✅ |
| 6 | `SEARCH_ROT_DEG` 0.5 → 0.25° (user) | Slides 0.83 s with the 0.5° turn (0.48 s for 0.5° → ~0.45 s expected) | 20:54 | **FAULT** at 37 s (first insert, y 0.0636) | 29 (0.48 s each) | Slides 0.84 → 0.48 s. Contact jumped to 7.47 N; every slide after it 12–19 N, nothing freed it → FAULT (see below) |
| 7 | `SEARCH_ROT_DEG` 0.25 → 0.5°; hole zone push 20 → **10 mm/s** (insert + short regrips; user) | 20:54 jam at 7.5 N after a ~4 N jump in one sample; 0.5° freed a jam at 20:51 | 21:02 | **FAULT** at 72 s (first insert, y 0.0574) | 65 | Peak 11.6 N (was 17–19). Got 4 mm further, then 24 slides at 5–10 N → FAULT (see below) |
| 8 | Long regrips (`REGRIP_ZONES`) push 30 → **45 mm/s** (user; idea F) | 3 × 5.7 s of push; rod through both sides | — | — | — | to run; watch friction vs 8 N contact (7.6 N at 30 mm/s) |
| 9 | Feed by force inside the hole (`waypoints.py` `_next_offset`; zones with `search_step_mm`): feed below contact, **hold** between contact and threshold, **back off 0.25 mm** at threshold; face search unchanged (user) | 21:02: feeding while pressed ratcheted 4 → 11 N | 21:08–21:18 (6 tries) | none got past the face | — | Link lost: 3 runs at 4–6 s; 21:17 (and 2 more, user) right when the push resumed after the face search (robot timestamp froze on the first PUSH tick), then ur_rtde aborts the process; no error on the pendant (user) → network drops, not the code. 21:16: face search 74 slides at 6–7 N on the coarse grid, stopped by hand |
| 9 (cont.) | same | | 21:21 | **FAULT** at 122 s (first insert, y 0.0598) | 106 (SHIFT 86 s, settle 12 s, push 15 s) | Feed by force works: force held at 4–7 N with back-offs (one ~11 N spike on the 2nd slide of each search), no 12–19 N ratchet. But 15 friction contacts from y 70.7 to 59.3, ~1 mm each; force rarely drops below 4 N after a slide → offsets run out |
| 10 | `SEARCH_RESET_MM` 1.0 → **0.3 mm**; hole push 10 → **5 mm/s** (user) | Fin stack: edges every 0.4–2.4 mm reused one search; 1–3 N overshoot per sample | 21:29 | link lost at regrip 4 (71 s) | 17 (first insert 2 + 2, regrip 1: 5 × 2, regrip 2: 1 + 2) | **Through the hole** (user: "worked so well"). Every fin contact freed in 1–2 slides, force 4–6.7 N, no FAULT. Steps 1–20 70.5 s vs 71.2 s (20:23): same time, but on a rough rod (21:21 needed 106 slides) |
| 11 | Hole push 5 → **7.5 mm/s** (user) | 21:29 got through at 5 mm/s; pushes ate the move / gripper gain | 21:34 | **DONE 78.2 s** (was 97.4) | 15 (2 per contact, 8 contacts) | First full cycle in Y2. Every fin contact freed in 1–2 slides; search force 4.1–6.1 N. Inserts: first 20.4 → 19.4, r1 11.8 → 8.6, r2 11.7 → 13.8, long r3–r5 5.7–6.2 → 3.9–4.2 s |
| 12 | `RESUME_DELAY` 1.0 → **0.3 s** (new setting, passed as `resume_delay`), `PAUSE_AFTER_MOVE` 0.1 → 0.05 s; hole push 7.5 → **10 mm/s** (user) | ~0.8 s waits before 3 moves (21:34); pushes 39.5 s | 21:40 (`RODS = [0]`, Y3 code otherwise idle) | **DONE 74.4 s** | 27 (face 2; regrip 2: 11 fin contacts, ~2 slides each) | "Really good" (user). First insert and regrip 1 without a fin contact; regrip 2 caught 11 fins (4.0–4.8 N) and got through. Waits 5.3 → 2.1 s. `RESUME_DELAY` also applies after a force stop on a free move (resumes 0.3 s after the force is low) |

### Run 21:40 (waits 0.3 / 0.05 s, hole 10 mm/s; DONE 74 s)

![breakdown](plots/breakdown.png)

![run 21:40](plots/run_214038_done.png)

- **97.4 → 78.2 → 74.4 s** (−24 % vs Y1), 60 % slider; final y 0.0452, empty at regrip 5 (0.17 N).
- Inserts 21:34 → 21:40: first 19.4 → 16.5, r1 8.6 → 3.4, r2 13.8 → 22.9 (11 fins), long r3–r5 3.8–4.1 s. Fin contacts vary a lot per run (21:34 spread over all inserts, 21:40 all in regrip 2).
- Waits 5.3 → 2.1 s (`RESUME_DELAY` 0.3 s); joint moves 9.8 → 8.1 s.

### Run 21:34 (all Y2 changes; DONE 78 s)

![breakdown 20:23 vs 21:34](plots/breakdown.png)

![run 21:34](plots/run_213407_done.png)

- **97.4 → 78.2 s** (−20 %), at 60 % slider; final y 0.0454, empty at regrip 5 (0.08 N).
- Saved: search slides 23 → 10.6 s (fin search: 2 slides per contact), gripper 13.7 → 4.4 s, moves 19.6 → 15.6 s, long regrips −5.6 s.
- Lost: push 35 → 39.5 s (hole zone 20 → 7.5 mm/s), waits 3.4 → 5.3 s.
- Waits: ~0.8 s before "above pick", "regrip 4: back", "regrip 5: back": a move waits for force < `THRESHOLD` for `resume_delay` 1 s; after a pressed push + 0.3 s release the 1 s isn't over yet (was hidden by the 1 s gripper wait). Candidate: `resume_delay` 1.0 → 0.3 s (~2.4 s).

### Run 21:29 (reset 0.3 mm, hole 5 mm/s; link lost at regrip 4)

![run 21:29](plots/run_212952_link_lost.png)

| Step | 20:23 (Y1) | 21:29 | Note |
|---|---|---|---|
| Moves + gripper (steps 1–6, 8–10, 12–14, 16–18, 20) | 21.3 s | 14.5 s | D + E: gripper 1.1 → 0.3 s each |
| First insert | 20.4 s | 21.4 s | face 2 slides; 1 fin contact (2 slides); 5 mm/s push |
| Regrip 1 insert | 11.8 s | 16.9 s | 5 fin contacts, 2 slides each |
| Regrip 2 insert | 11.7 s | 13.8 s | 2 contacts |
| Regrip 3 insert (long, 45 mm/s) | 5.8 s | **3.9 s** | no contact, peak 1.1 N |
| **Steps 1–20** | **71.2 s** | **70.5 s** | |

- Search per fin: hold at 4.0–4.3 N, 2nd slide 4.8–6.7 N (hold / back off) → free. No 10–19 N any more.
- Rest of the cycle not reached (link lost on regrip 4 back; known network drops).

### Run 21:21 (feed by force; FAULT) — friction, not misalignment

![fault run 21:21](plots/run_212116_fault.png)

| y (mm) | 76–72 | 72–70 | 70–66 | 66–62 | 62–58 |
|---|---|---|---|---|---|
| Push \|F\| median / p90 (N) | 0.7–0.9 / 1.4 | 1.2 / 1.5 | 2.8–3.0 / 3.8 | 2.0–2.1 / 3.7 | 3.3 / 3.9 |

- Push friction p90 3.8 N vs contact 4 N; the force jumps 1–3 N above that in a sample → a contact every ~1 mm. The search can't reduce friction, so after each slide the force stays ≥ 4 N and it slides on.
- 86 s of slides for 11 mm of progress. Same pattern as the long regrips in Y1 before their limits were raised above the friction (6 / 8 → 8 / 10 N, then no searches).

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| Hole zone 4 / 5.5 → 6 / 8 N (insert + short regrips) | Constants; same fix as the long regrips | More force jams the rod in the fins (user) | ❌ |
| No search in the hole at all: push, back off and retry at threshold | — | Each fin is a real edge to find (user) | ❌ |

- The "hole" is **a stack of fins with holes** (user): rough, every fin edge can catch. Contacts at 21:21 came every 0.4–2.4 mm (70.7, 68.3, 66.7, 65.6, 64.1, 62.8, 61.2, 60.6, 59.7, 59.3) → most "friction contacts" are fin edges.
- Fault cause: a contact < `SEARCH_RESET_MM` (1 mm) further in continues the old search (no fresh offsets) → with fins ~1 mm apart the 24 offsets run out (last: 59.3 → 59.8, continued at offset 13).

| Idea (fins) | Pros | Cons | Chosen? |
|---|---|---|---|
| **`SEARCH_RESET_MM` 1.0 → 0.3 mm** (each fin edge gets a fresh search) | Constant; fixes the fault path | A back-and-forth at one fin keeps resetting (never faults → stop by hand) | ✅ (user) |
| **Hole push 10 → 5 mm/s** | Softer hit on each fin edge (overshoot 1–3 N per sample now) | +1.7 s per insert / short regrip | ✅ (user) |
| HX711 80 Hz (RATE pin, C1) | 8× less overshoot at any speed | Hardware + noise; Arduino shared with Y3 | later |
| Wiggle (yaw + pitch about the tip) | Frees an edge-caught rod | New motion code | later |

| Wiggle / forceMode | Standard peg-in-hole | Big change | later |

### Run 21:02 (0.5°, hole 10 mm/s; FAULT) — search force

![fault run 21:02](plots/run_210219_fault.png)

- Steady push friction rose 2 → 4 N from y 70 to 57 (high-friction rod) → contacts every 1.5–3 mm (7 contacts).
- Force **ratchets up** during a search: 4.3 → 6.5 → 7.8 → 11 N. Each slide that starts between contact and threshold also feeds 0.25 mm in (feed rule: force < threshold) → presses harder until the threshold, then holds (no feed, no backoff). Nothing ever relieves it.

#### Reduce the force during search: options

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Feed by force**: slide feeds in only below contact; holds y between contact and threshold; **backs off `SEARCH_FEED_MM`** (0.25 mm) at or above threshold | Small change in `_next_offset`; force stays near the contact level; the rod gets a chance to relax | More re-pushes (each a soft 10 mm/s re-contact); S4 removed a backoff — that one backed off to 1.5 N, then pushed hard again at 20 mm/s | ✅ (user), inside the hole only |
| Hold only (feed off after a contact, no backoff) | One condition | Still stuck at whatever force the contact hit | ❌ |
| UR `forceMode` during the search (built-in F/T, ur_rtde): set a push force in y, slide in x/z | Standard UR peg-in-hole; force-controlled | Big change; UR3e F/T accuracy ~3.5 N ≈ the friction itself | later |
| Wiggle (yaw + pitch about the tip, S4 idea) | Frees a jammed rod | New motion code | later |
| Support the overhang / straighter rods | Fixes the cause | Mechanical | later |

### Run 20:54 (rot 0.25°; FAULT)

![fault run 20:54](plots/run_205409_fault.png)

- Face found after 4 slides (x −0.2, z +0.2 mm). Steady friction normal up to y 66 (0.9 N).
- At y 63.6 force jumped to **7.47 N** in one sample (threshold-as-contact → fine grid, centre kept ✅), then **12–19 N on all 24 no-feed slides**: the press is never released → FAULT.
- 20:51 (0.5°): a 6.19 N jump at 66.3 freed after 5 slides. One run each: 0.25° may be too small to free a jam.
- Hard step at y 63–66 mm in 3 of the 4 Y2 runs (Y1 runs: ~1 N there). Rods aren't straight (user) → the bend's orientation in the gripper changes per pick; likely the cause, not a setting.

| Run | acc j / l | rot | Median \|F\| y 75–70 / 70–66 / 66–62 (N) |
|---|---|---|---|
| 20:00 | 1 / 0.6 | 0.5 | 0.81 / 0.87 / 1.83 |
| 20:13 | 1 / 0.6 | 0.5 | 0.74 / 0.81 / 0.91 |
| 20:23 | 1 / 0.6 | 0.5 | 0.93 / 1.11 / 1.09 |
| 20:41 | 2 / 1.2 | 0 | 0.62 / 1.40 / 3.22 |
| 20:47 | 2 / 1.2 | 0 | 0.55 / 0.91 / (jam at 65.7) |
| 20:51 | 2 / 1.2 | 0.5 | 1.55 / 1.04 / (contact at 66.3) |
| 20:54 | 2 / 1.2 | 0.25 | 0.72 / 0.89 / 3.54 |

### Run 20:47 (fixes 1 + 2 + 3; FAULT)

![fault run 20:47](plots/run_204710_fault.png)

- At y 65.7 and 58.0 mm the force went from ~3 N to 6.95 N between two HX711 samples (12 mm/s × 0.1 s ≈ 1.2 mm): 1.5 N between contact and threshold is too small at 10 Hz.
- Threshold hit while pushing → slide on without a contact (`_on_force`): no `contact_y`, no new grid → **coarse ±1 mm grid** from the approach zone (80 offsets), no feed, pressed at **14–18 N** the whole time → FAULT.
- Same path can happen at 4 / 5.5 N if the force jumps > 1.5 N in one sample.
- Free move "above pick" force-stopped at 7.26 N at the start (before the grab); resumed by itself. Cause unknown (touched?).

### Run 20:41 (A + D + E; FAULT)

![fault run](plots/run_204104_fault.png)

- Friction in the hole rose early and high: **3.0–3.5 N from y 66 mm** (20:13 / 20:23: ~1 N until 62, 1.5–2.9 N after) → 4 N contacts at 64.3, 62.7, 58.7, 55.6 mm.
- Face touch only ~1 N (below the 2 N contact) → no face search this time.
- Each contact "further in" re-centres the search on the last offset → centre walked to x +0.8, z +0.8 mm; grid then reached 1.2 mm off the hole axis. Inside the hole the rod can't move that far (S4) → jammed, **force 10–17 N** while sliding (no-feed slides aren't force-limited, by design: "no backoff") → all 24 offsets used → FAULT.
- Higher friction: cause unknown (one run). Suspects: ~~rod seated differently after a 0.3 s grip~~ (user: not the cause); no ±0.5° turns any more (may have eased friction); fast slides (0.15 s) + 0.1 s settle judged on ~1 old HX711 sample.

- `LINEAR_ACC` is also the push's `speedL` acceleration (20–30 mm/s → no practical change).

### Search statistics, all runs (old Y4)

![search offsets](plots/search_offsets.png)

- Script: [search_stats.py](search_stats.py) (reads every run's `events.csv`).
- Face search found the hole within **−0.2…+0.8 mm** of the taught x/z; hole 1 mean (+0.13, +0.18) mm over 15 runs, i.e. within one 0.25 mm grid step. No consistent offset → correcting `ALIGN_HOLE` (idea H) gains nothing; the spread comes from bent rods (user).
- Slides per contact: median **6 → 2** (Y1 → final settings), but many more contacts: fins inside the hole, not the face, now cause most searches.
- A few contacts still need 10–30 slides → the search is the unreliable part (see Open / discussion).

## Decision / values

| Value | Old | New |
|---|---|---|
| `SEARCH_ROT_DEG` | 0.5° | 0 ❌ → 0.25° ❌ → 0.5° |
| Hole zone speed | 20 mm/s | 10 → 5 → 7.5 → 10 mm/s ✅ (DONE 21:34 / 21:40, Y3 22:23) |
| `RESUME_DELAY` (new in `main.py`) | 1.0 s | 0.3 s ✅ (DONE 21:34 / 21:40, Y3 22:23) |
| `PAUSE_AFTER_MOVE` | 0.1 s | 0.05 s ✅ (DONE 21:34 / 21:40, Y3 22:23) |
| `SEARCH_RESET_MM` | 1.0 mm | 0.3 mm ✅ (DONE 21:34 / 21:40, Y3 22:23) |
| Long regrip speed (`REGRIP_ZONES`) | 30 mm/s | 45 mm/s ✅ (DONE 21:34 / 21:40, Y3 22:23) |
| Search feed inside the hole (`waypoints.py`) | 0.25 mm in below threshold, else hold | in below contact, hold to threshold, back off 0.25 mm at threshold ✅ (DONE 21:34 / 21:40, Y3 22:23) |
| `GRIPPER_TIME` | 1.0 s | 0.3 s ✅ (DONE 21:34 / 21:40, Y3 22:23) |
| `JOINT_ACC`, `LINEAR_ACC` | 1.0 rad/s², 0.6 m/s² | 2.0 rad/s², 1.2 m/s² ✅ (DONE 21:34 / 21:40, Y3 22:23) |
| Hole zone contact / threshold (`INSERT_ZONES[-1]`, `SHORT_REGRIP_ZONES`) | 4 / 5.5 N | 5 / 6.5 N ❌ → back to 4 / 5.5 N (20:47) |
| `SETTLE_SECONDS` (`waypoints.py`) | 0.1 s | 0.2 s ✅ (DONE 21:34 / 21:40, Y3 22:23) |
| Search centre in the hole (`waypoints.py`) | re-centred on the last offset at each new contact | kept (zones with `search_step_mm`: hole zone, regrips) |

## Open

- Closed 2026-12-05 (user): no more robot runs in this project. Next steps → [test plan §7](../test_plan.md#7-discussion--next-steps).
- No-feed search slides aren't force-limited (S4 "no backoff"): 17 N seen at 20:41; Y3 run peaks 9.5–11.8 N vs 5–8 N thresholds.
- Idea C (leave the slow zone after the face search, ~8 s): not built, next step.
- Ideas I (HX711 80 Hz), J (blend radius), G (slider 100 %): not tried, next steps.
