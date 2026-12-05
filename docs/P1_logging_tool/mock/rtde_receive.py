"""Fake ur_rtde receive: robot clock = host/1.06, 500 Hz, delivery pauses, optional disconnect."""
import os, threading, time
RATE = 1 / 1.06
def sq(r): return int(r // 2) % 2           # square wave, period 4 s robot time
def robot_now(): return time.monotonic() * RATE
class RTDEReceiveInterface:
    def __init__(self, ip, frequency=-1.0, variables=[]):
        self._ts, self._f, self._conn = None, None, True
        self._k = int(robot_now() / 0.002)
        self._h0 = time.monotonic()
        self._dc = float(os.environ.get("FAKE_DISCONNECT_AT", "1e9"))
        threading.Thread(target=self._run, daemon=True).start()
        time.sleep(0.05)
    def _write(self, r):
        y = 0.3 + 0.02 * sq(r)
        vals = [r] + [0.1]*6 + [-0.3, -y, 0.2, 3.14, 0, 0] + [0]*6 + [0, 0, 9.81]
        if self._f: self._f.write(",".join(f"{v:.6f}" for v in vals) + "\n")
    def _run(self):
        while True:
            h = time.monotonic() - self._h0
            if h > self._dc: self._conn = False; return
            if not (h > 0.5 and h % 3 < 0.4):          # 0.4 s pause every 3 s
                while self._k * 0.002 <= robot_now():
                    r = self._k * 0.002; self._write(r); self._ts = r; self._k += 1
            time.sleep(0.001)
    def startFileRecording(self, fn, variables):
        self._f = open(fn, "w")
        hdr = ["timestamp"] + [f"{v}_{i}" for v, n in [("actual_q",6),("actual_TCP_pose",6),("actual_TCP_speed",6),("actual_tool_accelerometer",3)] for i in range(n)]
        self._f.write(",".join(hdr) + "\n"); return True
    def stopFileRecording(self): self._f.close(); self._f = None
    def getTimestamp(self): return self._ts
    def isConnected(self): return self._conn
    def disconnect(self): pass
