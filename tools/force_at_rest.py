"""Record the force topics for a few seconds at rest (used by C6 / C3 measure.py).

    sys.path.insert(0, "tools"); from force_at_rest import TopicRecorder, TOPICS, record, save
    rec = TopicRecorder(TOPICS); data = record(rec, 10); rec.stop(); save(data, path)
"""
import time

import numpy as np

from record_run import TopicRecorder  # noqa: F401  (re-exported)

TOPICS = ["/arduino_force_raw", "/arduino_force"]


def record(rec, seconds):
    """seconds of data from a started TopicRecorder -> {topic: (t from 0, values)} (host clock)."""
    for rows in rec.rows.values():
        rows.clear()
    time.sleep(seconds)
    out = {}
    for topic, rows in rec.rows.items():
        t = np.array([h for h, _ in rows])
        out[topic] = (t - t[0] if len(t) else t, np.array([d["data"] for _, d in rows]))
    return out


def save(data, path):
    """CSV: t_raw, raw_N, t_corrected, corrected_N."""
    (tr, raw), (tc, cor) = data["/arduino_force_raw"], data["/arduino_force"]
    n = min(len(raw), len(cor))
    np.savetxt(path, np.column_stack([tr[:n], raw[:n], tc[:n], cor[:n]]), delimiter=",",
               fmt="%.4f", header="t_raw,raw_N,t_corrected,corrected_N", comments="")
