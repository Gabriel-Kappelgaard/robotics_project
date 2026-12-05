#!/usr/bin/env python3
"""
Today's main.py console logs (ROS log files, before the csv log worked):
empty-check peaks and first-insert contact y, plus the step times of the
latest full run.

    python3 docs/Y1_full_cycle/ros_log_analysis.py
"""
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).parent
LOGS = sorted((HERE / "data/ros_logs").glob("*.log"))
LATEST = "python3_216851_1796493965398.log"
# Called "empty" by the code; what was it really (user / next push)?
TRUTH = {"python3_216851_1796493965398.log": "gripped (user)",
         "python3_207185_1796491966696.log": "empty (run ended OK)"}
LINE = re.compile(r"\[(\d+\.\d+)\] \[waypoint_move\]: (.*)")


def lines(path):
    return [(float(m.group(1)), m.group(2))
            for m in map(LINE.search, path.read_text().splitlines()) if m]


peaks, contacts = [], []   # (run no, peak, verdict) ; (run no, y)
for k, f in enumerate(LOGS):
    first = True
    for t, s in lines(f):
        m = re.match(r"peak ([\d.]+) N", s)
        if m:
            verdict = "empty" if "gripper empty" in s else "gripped"
            if verdict == "empty":
                verdict = "called empty: " + TRUTH.get(f.name, "unknown")
            peaks.append((k, float(m.group(1)), verdict))
        m = re.match(r"contact at y=([\d.]+)", s)
        if m and first:
            contacts.append((k, float(m.group(1))))
            first = False

fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4))
colors = {"gripped": "C0", "called empty: gripped (user)": "C3",
          "called empty: empty (run ended OK)": "C2", "called empty: unknown": "grey"}
for v, c in colors.items():
    pts = [(k, p) for k, p, vv in peaks if vv == v]
    if pts:
        a.plot(*zip(*pts), "o", color=c, label=v)
a.axhline(1.5, color="C3", ls="--", lw=1, label="EMPTY_BELOW now 1.5 N")
a.axhline(0.5, color="C2", ls=":", lw=1, label="proposal 0.5 N")
a.set_xlabel("run (today, in order)")
a.set_ylabel("peak |force| over first 25 mm (N)")
a.set_title("Empty check: gripped and empty overlap at 1-1.6 N", fontsize=10)
a.legend(fontsize=7)
b.plot(*zip(*[(k, y * 1000) for k, y in contacts]), "o", color="C0")
b.axhspan(70, 90, color="C1", alpha=0.15, label="slow face zone (90 -> 70 mm)")
b.axhline(80, color="C1", lw=1, label="FACE_Y 80 mm")
b.set_xlabel("run (today, in order)")
b.set_ylabel("first insert contact, TCP y (mm)")
b.set_title("First contact: 8/11 at 85.0-86.7 mm", fontsize=10)
b.legend(fontsize=7)
fig.tight_layout()
fig.savefig(HERE / "plots/ros_logs_empty_check_and_contact.png", dpi=110)

# Step times of the latest full run
ls = lines(HERE / "data/ros_logs" / LATEST)
starts = [(t, s) for t, s in ls if re.match(r"\[\d+/43\]|skip", s)] + [ls[-1]]
print(f"{LATEST}: {ls[-1][0] - ls[0][0]:.0f} s from connect to FAULT")
for (t0, s0), (t1, _) in zip(starts, starts[1:]):
    if t1 - t0 > 3:
        print(f"  {t1 - t0:5.1f} s  {s0}")
print("peaks:", [(k, p, v) for k, p, v in peaks])
print("first contacts (mm):", [round(y * 1000, 1) for _, y in contacts])
