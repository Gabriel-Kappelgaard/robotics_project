#!/usr/bin/env python3
"""
Plot runs made by record_run.py: one overview.png per run folder.

    python3 tools/plot_run.py runs/20261205-101500_weight_500g [more runs ...]
    python3 tools/plot_run.py runs/*            # re-plot everything

Panels (shared time axis, robot clock, 0 = first robot sample):
TCP position and speed in base_link (as in RViz / main.py), the robot's tool
accelerometer, then the topics (PANELS groups some on one axis).

For a topic's own analysis plots, import load_run() from here:
    sys.path.insert(0, "tools"); from plot_run import load_run
    run = load_run(path); run["robot"]["pose"], run["topics"]["arduino_force"]["data"]
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# Topics drawn on one shared axis: panel title -> topic csv names
PANELS = {"force (mN)": ["arduino_force", "arduino_force_raw"]}
BASE_LINK = np.array([-1, -1, 1])   # UR base -> base_link (180 deg about z)


def read_csv(path):
    """CSV with a header row -> {column: float array}."""
    with open(path) as f:
        names = f.readline().strip().split(",")
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if data.size == 0:
        return {n: np.array([]) for n in names}
    return {n: data[:, i] for i, n in enumerate(names)}


def vector(cols, prefix):
    """Columns prefix_0..prefix_n (ur_rtde file recording) -> N x n array."""
    keys = [k for k in cols if k.startswith(prefix) and k != prefix]
    return np.column_stack([cols[k] for k in keys]) if keys else None


def load_run(run_dir):
    """Run folder -> {"meta", "robot": {t, pose, speed, q, acc} or None, "topics"}.

    t is seconds from the first robot sample. pose/speed are in base_link
    (positions in m, rotation vector untouched); acc is the tool accelerometer.
    """
    run_dir = Path(run_dir)
    meta = json.loads((run_dir / "meta.json").read_text())
    robot, t0 = None, 0.0
    if (run_dir / "robot.csv").exists():
        cols = read_csv(run_dir / "robot.csv")
        t0 = cols["timestamp"][0]
        pose, speed = vector(cols, "actual_TCP_pose"), vector(cols, "actual_TCP_speed")
        pose[:, :3] *= BASE_LINK
        speed[:, :3] *= BASE_LINK
        robot = {"t": cols["timestamp"] - t0, "pose": pose, "speed": speed,
                 "q": vector(cols, "actual_q"),
                 "acc": vector(cols, "actual_tool_accelerometer")}
    topics = {}
    for f in sorted(run_dir.glob("*.csv")):
        if f.name != "robot.csv":
            cols = read_csv(f)
            cols["t"] = cols.pop("robot_t") - t0
            topics[f.stem] = cols
    return {"meta": meta, "robot": robot, "topics": topics, "t0": t0}


def plot_run(run_dir):
    run = load_run(run_dir)
    meta, robot, topics = run["meta"], run["robot"], run["topics"]
    panels = []                       # (title, [(label, t, y), ...])
    if robot is not None:
        t = robot["t"]
        p0 = robot["pose"][0, :3]
        panels.append(("TCP position − start (mm, base_link)",
                       [(a, t, 1000 * (robot["pose"][:, i] - p0[i])) for i, a in enumerate("xyz")]))
        panels.append(("TCP speed (mm/s, base_link)",
                       [(a, t, 1000 * robot["speed"][:, i]) for i, a in enumerate("xyz")]))
        if robot["acc"] is not None:
            panels.append(("tool accelerometer (m/s², tool flange)",
                           [(a, t, robot["acc"][:, i]) for i, a in enumerate("xyz")]))
    grouped = {n for names in PANELS.values() for n in names}
    for title, names in PANELS.items():
        lines = [(n, topics[n]["t"], topics[n]["data"]) for n in names
                 if n in topics and "data" in topics[n]]
        if lines:
            panels.append((title, lines))
    for name, cols in topics.items():
        if name not in grouped:
            panels.append((name, [(k, cols["t"], v) for k, v in cols.items()
                                  if k not in ("t", "host_t")]))

    fig, axes = plt.subplots(len(panels), 1, sharex=True, squeeze=False,
                             figsize=(10, 2.2 * len(panels) + 0.8))
    for ax, (title, lines) in zip(axes[:, 0], panels):
        for label, t, y in lines:
            ax.plot(t, y, lw=1, label=label)
        for r, _ in meta.get("pauses", []):
            ax.axvline(r - run["t0"], color="0.6", lw=0.6, ls=":")
        ax.set_title(title, fontsize=9, loc="left")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
    axes[-1, 0].set_xlabel("t (s, robot clock)" if robot is not None else "t (s, host clock)")
    status = "OK" if meta["ok"] else "BAD: " + "; ".join(meta["problems"])
    pauses = f"{len(meta.get('pauses', []))} RTDE pauses (dotted, data delayed not lost)"
    fig.suptitle(f"{Path(run_dir).name}   [{status}]   {pauses}\n{meta.get('note', '')}",
                 fontsize=9, color="black" if meta["ok"] else "red")
    fig.tight_layout()
    out = Path(run_dir) / "overview.png"
    fig.savefig(out, dpi=120)
    plt.close(fig)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("runs", nargs="+", help="run folders")
    for d in p.parse_args().runs:
        if (Path(d) / "meta.json").exists():
            print(plot_run(d))


if __name__ == "__main__":
    main()
