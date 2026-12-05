# C3 — Gripper mass

## Goal

- Mass below the gauge (gripper) and of the rod, for `corrected = raw − m·a_y` ([C6](../C6_remove_tare/README.md)).
- Pass: repeat runs agree within **±5 %** of their mean.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| **One 10 s reading, gauge axis vertical, m = \|raw\| / g** | Simplest; same flow as C6; no IMU | Relies on the C6 zero; pose tilt δ costs cos δ (3° → 0.1 %) | ✅ (user) |
| Down / up pair, m = \|F_down − F_up\| / 2g | Offset cancels | Two poses per reading; more script | ❌ (zero known since C6) |
| m = \|raw\| / \|a_y\| from the IMU | Any pose | Uncalibrated IMU (C2) | ❌ |
| Kitchen scale | Independent reference | Gripper must come off | optional |
| Fit m from a slow wrist rotation | Linearity check | Moving: inertia, hysteresis | ❌ |

## Setup

- Robot pose set **by the user** (gauge axis vertical), still while measuring.
- Firmware with the C6 zero (`F_OFFSET` −306973).
- Script: [measure.py](measure.py) `LABEL` — 10 s of `/arduino_force_raw`, prints raw mean, noise σ and **m = |raw mean| / g**; saves `data/<time>_<LABEL>.csv`, `plots/<time>_<LABEL>.png`.

## Method

- Gripper empty:
```bash
python3 docs/C3_gripper_mass/measure.py empty
```
- Rod gripped: `measure.py rod` → `ROD_MASS` = rod − empty.
- Put `GRIPPER_MASS`, `ROD_MASS` in the sketch, flash, then the [safety re-check](../C6_remove_tare/README.md#safety-re-check-after-step-3).

## Results

One 10 s reading, gripper empty, gauge axis vertical (pose set by the user), C6 zero flashed (2026-12-05). Judged enough by the user.

![empty](plots/20261205-121248_empty.png)

| Item | Value |
|---|---|
| raw mean | **+3.290 N** (n = 106, 10.6 Hz) |
| m = \|raw\| / g | **335.5 g** |
| Noise σ | 0.0 mN: every sample read 3.29 → below the 0.01 N step; resolution ±5 mN → **±0.5 g** |
| Rod | not measured (`ROD_MASS` stays 0.1 kg) |

- Takeaway: the gripper is 336 g, not the 0.5 kg guess.
- Sign: raw is **positive** in this pose, while the IMU read a_y ≈ −9.82 m/s² in the same kind of pose (C6 flash check) → `corrected = raw − m·a_y` adds the weight instead of removing it (see Open).

## Decision / values

- `GRIPPER_MASS` = **0.336 kg** (was 0.5, guessed). `ROD_MASS` = 0.1 kg unchanged (not measured).
- Order: C6 (done) → C3 (uses its zero).

## Open

- ⚠️ **Correction sign**: expected corrected ≈ 2·m·g ≈ 6.6 N at rest with the gauge axis vertical (> 5 N stop). Decide the fix before running `main.py`.
- `ROD_MASS` not measured (`measure.py rod`, if needed).
- Safety re-check (C6 + C3) after the sign is settled and the sketch is flashed.
