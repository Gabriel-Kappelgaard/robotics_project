#!/usr/bin/env python3
"""
Search statistics from the main.py run logs (docs/Y1_full_cycle/data/<run>/events.csv).
Old Y4 (improve search), merged into Y2.

    python3 docs/Y2_cycle_time/search_stats.py

plots/search_offsets.png
  left:  where the face search found the hole, relative to the taught hole
         x/z (first "further into the hole: new search around x z" of each
         rod's first insert), per rod / hole
  right: search slides per contact, Y1 runs vs the final Y2/Y3 settings
"""
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "docs/Y1_full_cycle/data"
OUT = Path(__file__).parent / "plots"
Y1_UNTIL = "20261205-202345"   # last Y1 run (before the Y2 changes)
FINAL_FROM = "20261205-212952"  # SEARCH_RESET_MM 0.3, fin-stack search onwards
CENTRE = re.compile(r"new search around x=([+-][\d.]+) z=([+-][\d.]+) mm")
ROD = re.compile(r"^(?:rod (\d+): )?insert$")


def events(run):
    import csv
    with open(run / "events.csv") as f:
        return list(csv.DictReader(f))


def face_offsets():
    """{rod: [(x, z) mm]} where each rod's first insert got into the hole."""
    out = {}
    for run in sorted(DATA.glob("*/events.csv")):
        seen = set()
        for e in events(run.parent):
            m, c = ROD.match(e["step_name"]), CENTRE.search(e["text"])
            if m and c and e["step_name"] not in seen:
                seen.add(e["step_name"])
                out.setdefault(int(m[1] or 1), []).append((float(c[1]), float(c[2])))
    return out


def slides_per_contact(first, last):
    """Search slides after each contact, runs with first <= name <= last."""
    counts = []
    for run in sorted(DATA.glob("*/events.csv")):
        if not first <= run.parent.name <= last:
            continue
        n = None
        for e in events(run.parent):
            if e["text"].startswith("contact at"):
                if n is not None:
                    counts.append(n)
                n = 0
            elif e["text"].startswith("search offset") and n is not None:
                n += 1
            elif e["text"].startswith("inserted after") and n is not None:
                counts.append(n)
                n = None
    return np.array(counts)


def main():
    OUT.mkdir(exist_ok=True)
    face = face_offsets()
    y1 = slides_per_contact("0", Y1_UNTIL)
    final = slides_per_contact(FINAL_FROM, "9")
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.5))
    for rod, pts in sorted(face.items()):
        p = np.array(pts)
        xy, n = np.unique(p, axis=0, return_counts=True)  # grid points repeat: size = count
        a.scatter(xy[:, 0], xy[:, 1], alpha=0.5, s=60 * n, label=f"rod / hole {rod} (n={len(p)})")
        for (x, z), k in zip(xy, n):
            if k > 1:
                a.annotate(str(k), (x, z), ha="center", va="center", fontsize=8)
        print(f"hole {rod}: n={len(p)} mean x={p[:, 0].mean():+.2f} z={p[:, 1].mean():+.2f} mm")
    a.axhline(0, color="k", lw=0.5)
    a.axvline(0, color="k", lw=0.5)
    a.set_xlabel("x offset from taught hole [mm]")
    a.set_ylabel("z offset from taught hole [mm]")
    a.set_title("Face search: where the hole was found", fontsize=10)
    a.set_aspect("equal")
    a.legend(fontsize=8)
    bins = np.arange(0, max(y1.max(), final.max()) + 2) - 0.5
    b.hist([y1, final], bins=bins, label=[
        f"Y1 (n={y1.size} contacts, median {np.median(y1):.0f})",
        f"final Y2/Y3 (n={final.size}, median {np.median(final):.0f})"])
    b.set_xlabel("search slides per contact")
    b.set_ylabel("contacts")
    b.set_title("Slides needed per contact", fontsize=10)
    b.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "search_offsets.png", dpi=120)
    print(f"slides per contact: Y1 median {np.median(y1):.0f} (n={y1.size}), "
          f"final median {np.median(final):.0f} (n={final.size})")


if __name__ == "__main__":
    main()
