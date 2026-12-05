# P1 — Logging + plot tool

## Goal

- Record short runs of robot + sensor data on **one clock**, plot them with one command.
- Pass: one command records, one plots; topic data lines up with robot data in time; bad runs are flagged.

## Ideas considered

| Idea | Pros | Cons | Chosen? |
|---|---|---|---|
| rosbag2 for everything (robot via `/joint_states`) | Standard ROS tool | Only joints (no TCP pose/speed); host clock; bags need extra reader for plotting | ❌ |
| Own RTDE poll loop in Python | Simple | Misses packets in the bursts after a pause | ❌ |
| **ur_rtde `startFileRecording`** for robot data | Every packet (500 Hz), robot timestamp, existing library | — | ✅ |
| Stamp topics with `rtde.getTimestamp()` on arrival | Robot clock directly | Wrong by up to 1 s during RTDE pauses | ❌ |
| Arduino `millis()` in each line | Exact sensor time | Firmware + bridge change; still needs mapping to robot clock | ❌ (later if needed) |
| **Host arrival time → robot time by a line fit** | Removes the ~6 % WSL clock drift; robust to pauses (fit uses earliest-arriving pair per bin) | Topic stamps are arrival times (serial + DDS latency, few ms) | ✅ |
| Abort runs on any RTDE pause | Simple | Pauses are frequent; robot data is delayed, not lost | ❌ (pauses only listed) |
| CSV + numpy + matplotlib | Already installed (pandas is not) | — | ✅ |

## Setup

- Files: [`tools/record_run.py`](../../tools/record_run.py), [`tools/plot_run.py`](../../tools/plot_run.py)
- Needs: ROS sourced, `arduino_bridge` running (or `--topics` with nothing / `--no-robot`).
- Runs alongside `main.py` (RTDE receive is read-only).

## Usage

| Do | Command |
|---|---|
| Record 10 s (robot + force) | `python3 tools/record_run.py LABEL --out docs/<topic>/data` |
| Longer / shorter | `-d 5` |
| Note in metadata | `--note "500 g weight, gauge axis down"` |
| Bench, no robot | `--no-robot` (host clock) |
| More topics (C2, C5) | `--topics /arduino_force /arduino_force_raw /arduino_accel` (type found automatically, fields flattened) |
| Plot | `python3 tools/plot_run.py docs/<topic>/data/*` → `overview.png` in each run folder |
| Own analysis | `from plot_run import load_run` (see docstring) |

- Run folder: `robot.csv` (ur_rtde), one `<topic>.csv` per topic (`robot_t`, `host_t`, fields), `meta.json`, `overview.png`.
- `meta.json`: git commit, note, clock fit (`host_per_robot_s`), pauses, `ok` + `problems`.
- **`ok: false` → delete and record again** (disconnect or lost packets). Ctrl+C alone doesn't mark it bad.
- Plot panels: TCP position (from start) and speed in **base_link**, tool accelerometer (robot's own, useful reference for C2/S1), force (corrected + raw on one axis), other topics one axis each. Grouping: `PANELS` in `plot_run.py`.

## Method (test without robot)

- URSim not usable today: PyCharm (Windows) holds port 30001 → URControl doesn't start.
- Mocked instead ([`mock/`](mock/)):
  - Fake `rtde_receive`: 500 Hz, robot clock = host / 1.06, 0.4 s delivery pause every 3 s, optional disconnect.
  - Fake Arduino publisher, 80 Hz; force and robot y both step every 2 s **of robot time**.
- Re-run:
  ```bash
  python3 docs/P1_logging_tool/mock/pub_force.py docs/P1_logging_tool/mock &
  PYTHONPATH=docs/P1_logging_tool/mock:$PYTHONPATH python3 tools/record_run.py mock_ok -d 9 --out runs
  FAKE_DISCONNECT_AT=3 PYTHONPATH=docs/P1_logging_tool/mock:$PYTHONPATH python3 tools/record_run.py mock_dc -d 6 --out runs
  python3 tools/plot_run.py runs/*
  python3 docs/P1_logging_tool/mock/check_alignment.py runs/*mock_ok
  ```

## Results (mock)

| Check | Result |
|---|---|
| Clock fit | `host_per_robot_s` = 1.060 (true 1.06) |
| Force vs robot y edges | 1–11 ms lag (≤ 12.5 ms publisher period) at 0.3, 2.3 … 8.3 s; no fit → ~0.5 s off by 8 s |
| Pauses | 2 of 0.4 s detected and listed; data complete (4221 robot samples ≈ 500 Hz) |
| Disconnect | Run stops, `ok: false`, red title |
| Missing topic | Error before anything is created |
| `--no-robot` | Topics on host clock, plot works |

![mock run](plots/mock_ok_overview.png)
- Force steps line up with robot y steps across the pauses (dotted).

![mock disconnect](plots/mock_disconnect_overview.png)
- Flagged BAD.

## Decision / values

- `POLL_S` 0.5 ms, `PAUSE_S` 50 ms, `DEAD_S` 2 s, `GAP_S` 50 ms (first robot run: ~2 % single missed packets + duplicate timestamps — normal, not flagged).
- Robot variables: `timestamp`, `actual_q`, `actual_TCP_pose`, `actual_TCP_speed`, `actual_tool_accelerometer`.
- `runs/` (default `--out`) is git-ignored; real data goes in `docs/<topic>/data/`.

## Open (needs the real robot)

- ✅ ur_rtde CSV header is `actual_TCP_pose_0` … (checked 2026-12-05).
- Real `host_per_robot_s` (expect ~1.06) and how often runs come out `ok: false`.
- Second RTDE client next to `main.py`: confirm no slowdown / no extra drops.
- Real latency of Arduino → bridge → recorder (only arrival time is known).

## Results (real robot, 2026-12-05)

![first force run](plots/robot_first_force_check.png)

| Check | Result |
|---|---|
| Run status | OK, no pauses, 8 s ([data](data/20261205-104828_first_force_check/)) |
| Clock fit | `host_per_robot_s` 0.972 (not the 1.06 seen on 2026-12-04) |
| Robot packets | 500 Hz; single missed packets normal (2–15 %), not flagged |
| Force rate | 93 samples / 8 s ≈ **11.6 Hz → HX711 in 10 Hz mode** |
| Noise at rest | raw ±3 mN, corrected ±10–20 mN → **IMU correction adds noise** (input for C2 / S1) |
