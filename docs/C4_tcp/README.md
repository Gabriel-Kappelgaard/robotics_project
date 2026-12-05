# C4 — TCP

## Goal

- Know the real TCP (rod/gripper tip) relative to the flange.
- Pass: value recorded; decide whether the robot setup changes.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| Set TCP in code (`setTcp`) | Lives in the repo | All poses in `main.py` move 75 mm | ❌ |
| Set TCP on the pendant | Standard UR way | Same pose shift; value outside the repo | ❌ |
| Shift / re-teach all poses | Poses match the real tip | Work + risk, no gain: robot already moves fine | ❌ |
| **Record the TCP in notes only** | No change to a working setup | Pose values are not tip positions | ✅ |

## Values (2026-12-05)

| Item | Value |
|---|---|
| Robot | **UR3e** (confirmed by user) |
| Real TCP (user) | **(0, 0, 0.250) m** from the flange, along tool z |
| TCP configured on pendant (FK fit 2026-12-04) | ≈ (−0.7, −0.1, 175.1) mm |
| Difference | real tip is **75 mm further along tool z** than the configured TCP |

## Consequences

- Poses in `main.py` are positions of the **configured** TCP (175 mm), not the tip. Not changed.
- Tool z points down (roll −180°) → the 75 mm only shifts **z**; x and y of the tip = x and y of the configured TCP.
  - Insert along y and `INSERT_ZONES` (`until_y`) are unaffected.
- Both TCPs lie on the wrist-3 axis → the wrist-3 turn in the search rotates about the tip too.
- S2 (distance sensor) and S4 (regrip) work along y → the offset doesn't matter there either.

## Open

- ✅ Code defaults `UR_TYPE` / `ur_type` changed `ur5e` → `ur3e` (RViz model only), 2026-12-05.
