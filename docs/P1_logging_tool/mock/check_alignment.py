#!/usr/bin/env python3
"""Mock test: robot y and force step at the same robot times; print edge lag (ms).

    python3 docs/P1_logging_tool/mock/check_alignment.py <mock run dir>
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[3] / "tools"))
from plot_run import load_run  # noqa: E402

run = load_run(sys.argv[1])
robot, force = run["robot"], run["topics"]["arduino_force"]
edges_y = robot["t"][1:][np.diff(robot["pose"][:, 1]) != 0]
edges_f = force["t"][1:][np.diff(force["data"]) != 0]
n = min(len(edges_y), len(edges_f))
print("robot y edges (s):", edges_y.round(3))
print("force edges   (s):", edges_f.round(3))
print("lag (ms):", ((edges_f[:n] - edges_y[:n]) * 1000).round(1), "(publisher at 80 Hz: 0-12.5 ms expected)")
