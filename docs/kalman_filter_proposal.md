# Proposal: Kalman filter for the force sensor's acceleration correction

Status: proposal, not implemented.

## 1. Problem

The strain gauge sees the force from contact **plus** the weight and inertia of
everything hanging below it (gripper, and the rod when held). Today
[`force_sensor.ino`](../arduino/force_sensor/force_sensor.ino) removes that on
the Arduino:

```
corrected = raw - (m * (gravity_z + linear_accel_z) - m_gripper * acc_tare)
```

with `gravity_z` and `linear_accel_z` from the BNO055 (IMUPLUS fusion). Known
weaknesses:

- The BNO055's linear acceleration is noisy, and its orientation (tilt) error
  leaks gravity into it as a slowly varying bias.
- Note: the BNO055 computes linear acceleration as accelerometer minus its
  gravity estimate, so `gravity_z + linear_accel_z` is essentially the raw
  accelerometer reading. The tilt error cancels in that sum, but the
  accelerometer's own noise and offset remain.
- The robot knows its own commanded motion exactly and with no sensor noise,
  but this is not used.

The goal is a more accurate correction, so the force stop threshold can be
lower without false stops while the arm moves.

## 2. Proposed design

### 2.1 Move the fusion to the PC, into `arduino_bridge`

`arduino_bridge` already owns the serial port and `/gripper_cmd` (so it knows
the mass state). It gets the fusion; the Arduino becomes a plain sensor.

```
Arduino (80 Hz)                         arduino_bridge (PC)
  raw_mN, lin_z, grav_z  --serial-->      KF + mass state  --> /arduino_force      (corrected, as today)
                                          ^                --> /arduino_force_raw  (as today)
RTDE receive (500 Hz)                     |
  target TCP speed + pose ---------------+
/gripper_cmd ---------------------------> mass state (and "G<n>" to the Arduino, as today)
```

- **Arduino**: stops computing the correction. Streams, per HX711 sample,
  `raw_mN,lin_z,grav_z` (signed ints; accelerations in mm/s²). Keeps the HX711
  tare at boot (the Uno resets when the bridge opens the port, so the tare
  happens at bridge start; keep the arm still then, as today).
- **Bridge**: computes the corrected force and publishes it on
  `/arduino_force` as `Int32` mN magnitude. **The interface `waypoints.py`
  uses does not change.**
- Tuning becomes a ROS parameter change instead of a reflash.

### 2.2 Model input (prediction): the robot's target TCP acceleration

A second `RTDEReceiveInterface` in the bridge (RTDE allows several clients, so
this runs next to `waypoints.py`'s control and receive interfaces).

1. `getTargetTCPSpeed()` → `[vx, vy, vz, wx, wy, wz]` in the UR base frame.
2. Finite difference with the robot's own `getTimestamp()`:
   `a_base = (v_k - v_{k-1}) / (t_k - t_{k-1})`. The target speed is the
   controller's smooth trajectory, so differencing it is not noisy (the actual
   speed would be).
3. Project onto the gauge axis: with `R = Rotation.from_rotvec(getTargetTCPPose()[3:])`
   (TCP → base) and `axis_tcp` the fixed gauge axis in the TCP frame (the mount
   rotation; `[0, 0, 1]` if the gauge is along tool z),
   `u = R.apply(axis_tcp)` and `a_robot = u · a_base`.
4. Store `(t_pc, a_robot, g_robot, |v|)` in a short ring buffer (~0.5 s).

Only the axis is needed, not the full mount rotation, because the gauge
measures along one axis and the BNO055 z is aligned with it.

### 2.3 Filter

Two states along the gauge axis, `x = [e, b]` (m/s²):

| State | Meaning | Model |
|---|---|---|
| `e` | robot tracking error: true acceleration minus target | first-order Markov, `e_{k+1} = φ e_k + w_e`, `φ = exp(-dt/τ_e)` |
| `b` | IMU bias (BNO tilt error leaking gravity into linear accel, accelerometer offset) | random walk, `b_{k+1} = b_k + w_b` |

```
F = [[φ, 0],        H = [1, 1]
     [0, 1]]

Q = diag(σ_e² (1 - φ²),  q_b · dt)
R = σ_imu²

z     = a_imu - a_robot = e + b + v        (a_imu = BNO055 linear_accel_z)
a_hat = a_robot + e_hat
```

**Bias learning at standstill.** `e` and `b` enter `z` the same way; they are
separated by their dynamics and by one extra piece of knowledge: when the
robot is standing still, the tracking error is ~0. So `σ_e` is switched by the
robot's state (from `|v|` in the buffer):

- moving: `σ_e = σ_e_moving` → innovations go mostly into `e`;
- still: `σ_e = σ_e_still` (small) → `e` decays and innovations go into `b`.

So the bias is learned every time the robot stands still (every waypoint
pause), and held while it moves.

**Timing.** The filter runs once per Arduino sample (HX711 rate, 80 Hz or
10 Hz). For a sample received at PC time `t`, the robot values are
interpolated from the buffer at `t - delay`. `delay` is a parameter, found
offline by cross-correlation (section 4.2). It lumps BNO055 filter delay,
serial latency, RTDE latency, and the controller's tracking lag.

**Force correction** (same tare structure as today):

```
f_axis    = g_axis + a_hat
corrected = raw - (m * f_axis - m_gripper * f_axis_tare)
```

`m` comes from `/gripper_cmd`; `f_axis_tare` is the mean of the first ~20
samples after the bridge opens the port.

**Gravity (optional, recommended).** `g_axis` can come from the robot instead
of the BNO055: `g_robot = 9.81 * u[2]` (UR base z up, robot floor-mounted). It
is exact. Note that with the BNO055's `grav_z`, the tilt error that `b`
estimates is still in the gravity term, so `g_robot` is what lets the bias
state actually improve the result. With `grav_z` + `a_hat`, the tilt error is
added back.

**Fallback.** If there is no robot data (bridge started before the robot,
RTDE dropped, buffer stale), publish the IMU-only correction (today's method)
and warn. `/arduino_force` must never stop, or `waypoints` stops the robot on
a stale signal.

**What the filter can't do.** It never uses the gauge reading, only
accelerations, so it cannot filter away a real contact force. It also does not
model vibration of the gripper on the gauge (mass on a spring), and at 10 Hz
the HX711 averages over ~100 ms, so a fast acceleration spike is smeared in
`raw` but not in `a_hat`. If 10 Hz is used, low-pass `a_hat` the same way.

### 2.4 Library

[filterpy](https://filterpy.readthedocs.io/) `KalmanFilter`. Install like ur_rtde:

```bash
pip install --user --break-system-packages filterpy
```

The filter is 2×2, so ~10 lines of numpy would also do (section 3.3). filterpy
is suggested because it is a known, tested implementation and keeps the bridge
code short; numpy-only avoids a dependency. Either is fine.

## 3. Code sketch

Sketch only: names and defaults are suggestions, not tested.

### 3.1 Filter

```python
import numpy as np
from filterpy.kalman import KalmanFilter


class AxialAccelKF:
    """x = [e, b]: robot tracking error and IMU bias along the gauge axis (m/s^2)."""

    def __init__(self, dt, tau_e=0.05, sigma_e_moving=0.3, sigma_e_still=0.01,
                 q_b=1e-4, r=0.03**2):
        phi = np.exp(-dt / tau_e)
        self.kf = KalmanFilter(dim_x=2, dim_z=1)
        self.kf.F = np.diag([phi, 1.0])
        self.kf.H = np.array([[1.0, 1.0]])
        self.kf.R = np.array([[r]])
        self.kf.P = np.diag([sigma_e_moving**2, 0.5**2])  # bias unknown at start
        self.q_moving = np.diag([sigma_e_moving**2 * (1 - phi**2), q_b * dt])
        self.q_still = np.diag([sigma_e_still**2 * (1 - phi**2), q_b * dt])

    def step(self, a_imu, a_robot, moving):
        """One Arduino sample. Returns the estimated axial acceleration a_hat."""
        self.kf.Q = self.q_moving if moving else self.q_still
        self.kf.predict()
        self.kf.update(a_imu - a_robot)
        return a_robot + self.kf.x[0, 0]
```

### 3.2 Bridge changes

```python
import threading
import time
from collections import deque

import numpy as np
from rtde_receive import RTDEReceiveInterface
from scipy.spatial.transform import Rotation

G = 9.81


class RobotAccel:
    """Polls RTDE in a thread; keeps (t_pc, a_axis, g_axis, speed) for ~0.5 s."""

    def __init__(self, ip, axis_tcp=(0.0, 0.0, 1.0)):
        self.rr = RTDEReceiveInterface(ip)
        self.axis_tcp = np.array(axis_tcp)
        self.buf = deque(maxlen=250)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        last_t = last_v = None
        while True:
            t_r = self.rr.getTimestamp()
            if t_r != last_t:
                v = np.array(self.rr.getTargetTCPSpeed()[:3])
                if last_t is not None:
                    a = (v - last_v) / (t_r - last_t)
                    u = Rotation.from_rotvec(self.rr.getTargetTCPPose()[3:]).apply(self.axis_tcp)
                    self.buf.append((time.monotonic(), u @ a, G * u[2], np.linalg.norm(v)))
                last_t, last_v = t_r, v
            time.sleep(0.001)

    def at(self, t, max_age=0.1):
        """Values interpolated at PC time t, or None if there is no fresh data."""
        if not self.buf or t - self.buf[-1][0] > max_age:
            return None
        cols = np.array(self.buf).T
        return [np.interp(t, cols[0], c) for c in cols[1:]]  # a_axis, g_axis, speed


# In ArduinoBridge:
#   new parameters: robot_ip, delay_s, axis_tcp, gripper_mass, rod_mass,
#                   gravity_from_robot (bool), kf tuning values
#
#   __init__:   self._robot = RobotAccel(robot_ip, axis_tcp)
#               self._kf = AxialAccelKF(dt=1 / 80)
#               self._m = gripper_mass;  self._tare = []      # first samples
#
#   _on_gripper_cmd(msg):
#               self._m = gripper_mass + (rod_mass if msg.data else 0.0)
#               self._ser.write(f'G{msg.data}\n'.encode())    # as today
#
#   per line "raw_mN,lin_z,grav_z" (t = time.monotonic() when read):
def correct(self, t, raw, lin_z, grav_z):
    r = self._robot.at(t - self.delay_s)
    if r is None:                               # no robot: today's IMU-only method
        f_axis = grav_z + lin_z
    else:
        a_robot, g_robot, speed = r
        a_hat = self._kf.step(lin_z, a_robot, moving=speed > 1e-3)
        f_axis = (g_robot if self.gravity_from_robot else grav_z) + a_hat
    if len(self._tare) < 20:                    # arm still after the Arduino's tare
        self._tare.append(f_axis)
    f_tare = np.mean(self._tare)
    return raw - (self._m * f_axis - self.gripper_mass * f_tare)
```

Publish `abs(corrected)` on `/arduino_force` and `abs(raw)` on
`/arduino_force_raw`, as today. For tuning, also publish the IMU-only and
robot-only corrections (e.g. `/arduino_force_imu`, `/arduino_force_robot`) so
all can be plotted side by side in `rqt_plot`.

### 3.3 numpy-only alternative

```python
x, P = np.zeros(2), np.diag([0.1, 0.25])
H = np.array([1.0, 1.0])

def step(z, F, Q, r):
    global x, P
    x, P = F @ x, F @ P @ F.T + Q          # predict
    S = H @ P @ H + r
    K = P @ H / S
    x = x + K * (z - H @ x)                # update
    P = P - np.outer(K, H @ P)
    return x
```

## 4. Tuning and validation

### 4.1 Record

All recordings without contact, with the gripper on (and once with the rod).

1. **Rest**, 30 s, several orientations: gives `R = var(lin_z)` and the
   initial bias range.
2. **Free motion**: the waypoint list (or `main.py`) at normal and at higher
   speeds/accelerations, no contact.

What to record, on one clock:

- Easiest: a `log_csv` option in the bridge that writes every Arduino sample
  (`t_pc, raw, lin_z, grav_z`) and every robot sample (`t_pc, t_robot, v, pose`)
  with `time.monotonic()`. Both come from the same process, so they share a
  clock.
- Or publish the inputs as topics and `ros2 bag record` them (one clock: the
  receive time).
- Or `RTDEReceiveInterface.startFileRecording(file, [...])` for the robot side
  (500 Hz, CSV). Its timestamps are the robot's clock, so the offset to the
  Arduino log has to be found too (the cross-correlation below finds it if the
  search range is wide enough).

### 4.2 Find the delay

Cross-correlate the IMU and the robot acceleration over a range of delays:

```python
d_grid = np.arange(0.0, 0.2, 0.002)
score = [np.corrcoef(lin_z, np.interp(t_imu - d, t_rob, a_rob))[0, 1] for d in d_grid]
delay = d_grid[np.argmax(score)]
```

Check the same against `raw` (raw vs `m * a_robot`): the HX711 and the BNO055
are read together but filter differently, so the gauge's delay may differ from
the IMU's. If it does, use the gauge's delay for the robot term.

### 4.3 Tune and compare (offline)

The filter only depends on the logged inputs, so replay the log offline and
sweep `delay`, `τ_e`, `σ_e_moving`, `q_b` without touching the robot. Start
values (guesses, to be replaced by the logs):

| Parameter | Start | From |
|---|---|---|
| `R` | `var(lin_z)` at rest | rest recording |
| `τ_e` | 0.05 s | settling time of `lin_z - a_robot` after a move ends |
| `σ_e_moving` | 0.3 m/s² | `std(lin_z - a_robot)` while moving, minus the noise |
| `σ_e_still` | 0.01 m/s² | small |
| `q_b` | 1e-4 (m/s²)²/s | bias drift between pauses |

Compare the corrected force over the free-motion runs (should be ~0):

| Method | `f_axis` |
|---|---|
| IMU-only (today) | `grav_z + lin_z` |
| Robot-only | `g_robot + a_robot` |
| KF | `g_robot + a_robot + e_hat` |

Report `std` and also the 99th percentile / max of `|corrected|`, because the
force stop reacts to peaks, not to the std. Pick the simplest method that is
good enough. A toy simulation with guessed numbers gave robot-only the lowest
std and the KF the lowest peak, so robot-only may win; only the real logs can
tell.

Then check on the robot: free motion with the chosen method and threshold
gives no false stops, and a known push (e.g. a scale or a known weight) still
reads correctly.

## 5. Side notes

- **Robot accelerometer.** `getActualToolAccelerometer()` (the tool flange
  accelerometer, 500 Hz, on the robot's clock) can replace the BNO055 as the
  measurement `z`. It needs no delay estimation against the robot data. Its
  frame and noise level are not checked here; log it next to the BNO055 in the
  free-motion runs and compare.
- **Rotational terms.** The gauge is offset from the TCP by `r`, so it also sees
  `α × r + ω × (ω × r)`. With `ACC_J = 0.5 rad/s²`, `SPEED_J = 0.5 rad/s` and
  `r = 0.1 m` that is ≤ 0.05 + 0.025 m/s², i.e. ≤ ~40 mN with 0.5 kg, versus a
  threshold of ~500 mN. Negligible at these speeds; setting the TCP on the
  pendant at the sensor removes it entirely.
- **Assumptions.** UR base z points up (floor mount); the BNO055 z is aligned
  with the gauge axis (already required by the sketch); `getTargetTCPSpeed()`
  and `getTargetTCPPose()` are read separately, so they may come from adjacent
  RTDE packets (2 ms apart, negligible).

## 6. Rollout

1. Arduino streams `raw,lin_z,grav_z`; the bridge computes today's IMU-only
   correction on the PC. No behaviour change: check `/arduino_force` matches the
   old values.
2. Add RTDE receive and logging; record (4.1); find the delay and tune offline
   (4.2, 4.3).
3. Switch `/arduino_force` to the chosen method; validate on the robot.
