# C3 — Gripper mass

## Goal

- Mass below the gauge (gripper) and of the rod, for `corrected = raw − m·a_y` ([C6](../C6_remove_tare/README.md)).
- Pass: repeat runs agree within **±5 %** of their mean.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **Gauge axis down / up, m = \|F_down − F_up\| / 2g** | Offset cancels (works before C6); a small tilt only costs cos δ | Two wrist turns per repeat | ✅ |
| m = (F_down − F_up) / (a_down − a_up) with IMU a_y | Same runs; tests the firmware **sign** | IMU scale not calibrated (C2); more script | ❌ (kept simple) → sign is checked by the C6 pass check down/up |
| One pose: m = (F_vertical − offset) / g | Half the runs | Needs C6 offset first; offset error goes straight into m | ❌ |
| Kitchen scale | Independent reference | Gripper must come off; "part below the gauge" is hard to define | optional, by hand |
| Fit m from a slow wrist rotation (F vs a_y) | Many a_y values, linearity check | Moving: inertia, hysteresis | ❌ |
| Rod mass = rod − empty (both down/up) | Same method, same gauge | Two uncertainties add | ✅ |
| Rod mass from scale only | Easy (rod comes off) | — | optional cross-check |

## Setup

- Robot moved **by hand / pendant** to gauge axis down / up, still while measuring.
- Script: [measure.py](measure.py) `empty|rod` — asks you to turn the axis DOWN (Enter → 10 s), then UP (Enter → 10 s); prints m for this pair and for all pairs so far (mean, σ, max deviation, PASS), `GRIPPER_MASS`, `ROD_MASS`. Saves `data/<time>_<label>_down|up.csv`, `data/masses.csv`, `plots/<time>_<label>.png`.
- Any `F_OFFSET` in the firmware (it cancels).
- Commit: _(fill in)_.

## Method

- Gripper empty, ≥ 5 times (move away and back each time):
```bash
python3 docs/C3_gripper_mass/measure.py empty
```
- Rod gripped (`ros2 topic pub --once /gripper_cmd std_msgs/msg/Int32 "{data: 1}"`), ≥ 5 times: `measure.py rod`.
- Put `GRIPPER_MASS`, `ROD_MASS` (and C6's `F_OFFSET`) in the sketch, flash, then [C6](../C6_remove_tare/README.md#method) steps 4–5.

## Results

_(after the robot runs)_

| Item | Empty (gripper) | Rod |
|---|---|---|
| m (mean) | — g | — g (rod − empty) |
| Repeatability σ (pairs) | — g (n = ) | — g |
| Noise of one pair | — g | — g |
| Max deviation from mean (pass ±5 %) | — % | — % |
| Kitchen scale (optional) | — g | — g |
| Uncertainty (2σ) | — g | — g |

- Plots: `plots/<time>_<label>.png` — raw force down/up vs time, m per pair with ±5 % band.
- Uncertainty: repeatability + noise; a tilt δ of the hand-set pose scales m by cos δ (5° → 0.4 %); IMU not used.

## Decision / values

- `GRIPPER_MASS` = _TODO_ kg (was 0.5, guessed), `ROD_MASS` = _TODO_ kg (was 0.1).
- Order: C6's offset and C3's masses come from one session; C6's **pass check** needs C3 → graph keeps `C3 → C6`.

## Open

- Robot runs, results table, plot.
- If the C6 check reads ≈ ±2·m·g at down/up (instead of ≈ 0): the sign of `load` in the sketch is wrong → flip it.
