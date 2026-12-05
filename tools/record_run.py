#!/usr/bin/env python3
"""
Record one short run: robot data over RTDE + ROS topics, all on the robot clock.

Run (ROS sourced, arduino_bridge running; can run alongside main.py):
    python3 tools/record_run.py LABEL [-d 10] [--out runs] [--ip 192.168.1.254]
    python3 tools/record_run.py LABEL --topics /arduino_force /arduino_accel
    python3 tools/record_run.py LABEL --no-robot     # bench: host clock only
Stop early with Ctrl+C. Then plot: python3 tools/plot_run.py <run dir>

Writes <out>/<YYYYmmdd-HHMMSS>_<label>/:
    robot.csv     every RTDE packet (ur_rtde file recording), robot timestamp
    <topic>.csv   one per topic: robot_t, host_t, message fields (flattened)
    meta.json     settings, git commit, clock fit, pauses, ok / why not

One clock: topic messages have no stamp and the WSL clock runs ~6 % fast, so
each message gets the host time it arrived, and host time is mapped onto the
robot timestamp by a line fitted to (host time, robot timestamp) pairs polled
during the run. RTDE packets can arrive late (0.1-1 s pauses on this network);
the fit uses the earliest-arriving pair per time bin, so pauses don't bend it.
Pauses are listed in meta.json. A disconnect or lost packets mark the run
ok=false: throw it away and record again.
"""
import argparse
import csv
import json
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

ROBOT_VARS = ["timestamp", "actual_q", "actual_TCP_pose", "actual_TCP_speed",
              "actual_tool_accelerometer"]
DEFAULT_TOPICS = ["/arduino_force", "/arduino_force_raw"]
POLL_S = 0.0005      # robot timestamp poll period
PAUSE_S = 0.05       # robot timestamp frozen this long (host time) = a pause
DEAD_S = 2.0         # frozen this long = link dead, run is bad
GAP_S = 0.05         # robot timestamp step > this = lost data (single missed packets are normal)


def flatten(d, prefix=""):
    """Nested message dict -> flat {'a.b': v, 'c0': v, ...}."""
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(flatten(v, key + "."))
        elif isinstance(v, (list, tuple)):
            out.update({f"{key}{i}": x for i, x in enumerate(v)})
        else:
            out[key] = v
    return out


class TopicRecorder:
    """Subscribe to topics (types looked up from the graph), keep (host_t, fields)."""

    def __init__(self, topics):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.utilities import get_message

        rclpy.init()
        self._rclpy = rclpy
        self.node = rclpy.create_node("record_run")
        self.rows = {t: [] for t in topics}
        types = self._wait_for_types(topics)
        for t in topics:
            cb = (lambda t: lambda msg: self.rows[t].append(
                (time.monotonic(), flatten(message_to_ordereddict(msg)))))(t)
            self.node.create_subscription(get_message(types[t]), t, cb, 100)
        self._exec = SingleThreadedExecutor()
        self._exec.add_node(self.node)
        threading.Thread(target=self._exec.spin, daemon=True).start()

    def _wait_for_types(self, topics, timeout=3.0):
        end = time.monotonic() + timeout
        while True:
            known = dict((n, ts[0]) for n, ts in self.node.get_topic_names_and_types())
            missing = [t for t in topics if t not in known]
            if not missing:
                return known
            if time.monotonic() > end:
                raise SystemExit(f"no publisher for {missing} (arduino_bridge running?)")
            time.sleep(0.1)

    def stop(self):
        self._exec.shutdown()
        self.node.destroy_node()
        self._rclpy.try_shutdown()


def fit_clock(pairs, n_bins):
    """host = a * robot + b, from the earliest-arriving pair in each bin."""
    h, r = np.array(pairs).T
    lag = h - r
    edges = np.linspace(r[0], r[-1], n_bins + 1)
    idx = np.clip(np.searchsorted(edges, r, side="right") - 1, 0, n_bins - 1)
    best = [np.flatnonzero(idx == i)[np.argmin(lag[idx == i])]
            for i in range(n_bins) if np.any(idx == i)]
    a, b = np.polyfit(r[best], h[best], 1)
    return a, b


def git_version():
    try:
        sha = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], text=True).strip()
        dirty = subprocess.call(["git", "diff", "--quiet", "HEAD"]) != 0
        return sha + ("-dirty" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("label", help="short name for the run, e.g. weight_500g")
    p.add_argument("-d", "--duration", type=float, default=10.0, help="seconds (default 10)")
    p.add_argument("--out", default="runs", help="folder for run folders (default runs/)")
    p.add_argument("--ip", default="192.168.1.254", help="robot IP (URSim: 127.0.0.1)")
    p.add_argument("--topics", nargs="*", default=DEFAULT_TOPICS, help="ROS topics to record")
    p.add_argument("--no-robot", action="store_true", help="no RTDE; topics on host clock")
    p.add_argument("--note", default="", help="free text saved in meta.json")
    args = p.parse_args()

    topics = TopicRecorder(args.topics) if args.topics else None  # fails early
    run_dir = Path(args.out) / f"{datetime.now():%Y%m%d-%H%M%S}_{args.label}"
    run_dir.mkdir(parents=True)
    meta = {"label": args.label, "note": args.note, "git": git_version(),
            "start": datetime.now().isoformat(timespec="seconds"),
            "duration_s": args.duration, "topics": args.topics,
            "robot_ip": None if args.no_robot else args.ip, "ok": True, "problems": []}

    rtde = None
    if not args.no_robot:
        from rtde_receive import RTDEReceiveInterface
        rtde = RTDEReceiveInterface(args.ip, -1.0, ROBOT_VARS)
        rtde.startFileRecording(str(run_dir / "robot.csv"), ROBOT_VARS)

    pairs, pauses = [], []          # (host, robot) when robot t changes; [robot_t, s]
    t0 = time.monotonic()
    last_r, last_h = None, t0
    print(f"recording {args.duration:.0f} s -> {run_dir}  (Ctrl+C stops early)")
    try:
        while time.monotonic() - t0 < args.duration:
            h = time.monotonic()
            if rtde is not None:
                r = rtde.getTimestamp()
                if r != last_r:
                    if last_r is not None and h - last_h > PAUSE_S:
                        pauses.append([round(last_r, 4), round(h - last_h, 3)])
                    pairs.append((h, r))
                    last_r, last_h = r, h
                elif h - last_h > DEAD_S or not rtde.isConnected():
                    meta["problems"].append("RTDE link dead (disconnect)")
                    break
            time.sleep(POLL_S)
    except KeyboardInterrupt:
        meta["problems"].append("stopped early (Ctrl+C)")
    meta["recorded_s"] = round(time.monotonic() - t0, 2)

    if rtde is not None:
        rtde.stopFileRecording()
        rtde.disconnect()
    if topics is not None:
        topics.stop()

    # Clock: host -> robot timestamp
    if rtde is not None and len(pairs) > 10:
        n_bins = int(np.clip(meta["recorded_s"], 2, 30))
        a, b = fit_clock(pairs, n_bins)
        to_robot = lambda h: (h - b) / a
        meta["clock"] = {"t": "robot timestamp (s)", "host_per_robot_s": round(a, 5)}
        meta["pauses"] = pauses
        meta["max_pause_s"] = max((s for _, s in pauses), default=0.0)
        robot_t = np.loadtxt(run_dir / "robot.csv", delimiter=",", skiprows=1,
                             usecols=0, ndmin=1)
        dt = np.diff(robot_t)
        nominal = np.median(dt)
        gaps = int(np.sum(dt > GAP_S))
        meta["robot_rate_hz"] = round(1 / nominal, 1)
        meta["robot_samples"] = int(dt.size + 1)
        meta["robot_missed_packets"] = int(np.clip(np.round(dt / nominal) - 1, 0, None).sum())
        if gaps:
            meta["problems"].append(f"{gaps} gaps > {GAP_S} s in robot timestamp (lost data)")
    else:
        if rtde is not None:
            meta["problems"].append("too few robot samples")
        to_robot = lambda h: h - t0
        meta["clock"] = {"t": "host monotonic since start (s), NOT robot time"}

    if topics is not None:
        for t, rows in topics.rows.items():
            name = t.strip("/").replace("/", "_")
            fields = list(rows[0][1]) if rows else []
            with open(run_dir / f"{name}.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["robot_t", "host_t"] + fields)
                for h, d in rows:
                    w.writerow([f"{to_robot(h):.4f}", f"{h:.4f}"] + [d[k] for k in fields])
            meta.setdefault("topic_samples", {})[t] = len(rows)
            if not rows:
                meta["problems"].append(f"no messages on {t}")

    meta["ok"] = not any("Ctrl+C" not in s for s in meta["problems"])
    (run_dir / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    status = "OK" if meta["ok"] else "BAD, record again: " + "; ".join(meta["problems"])
    print(f"{status}\n  {run_dir}  pauses: {len(pauses)}, max {meta.get('max_pause_s', 0)} s")


if __name__ == "__main__":
    main()
