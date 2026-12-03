"""moveJ nudge, moveL up 5 cm, moveL back, moveJ back, with ur_rtde."""
import math
import sys
import time

from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface

SPEED_J, ACC_J = 0.2, 0.2     # rad/s, rad/s^2
SPEED_L, ACC_L = 0.05, 0.1    # m/s, m/s^2
OK_SAFETY_MODES = (1, 2)      # NORMAL, REDUCED (UR safety-mode enum, from memory)
TIMEOUT_S = 30.0


def joints_arrived(rr, q):
    err = max(abs(a - b) for a, b in zip(rr.getActualQ(), q))
    return err < 1e-3 and max(abs(v) for v in rr.getActualQd()) < 1e-3


def pose_arrived(rr, pose):
    err = math.dist(rr.getActualTCPPose()[:3], pose[:3])
    return err < 0.002 and math.hypot(*rr.getActualTCPSpeed()[:3]) < 0.001


def wait_for(rr, arrived):
    """Poll until arrived() is true; raise if the robot stops or times out."""
    t_end = time.monotonic() + TIMEOUT_S
    while time.monotonic() < t_end:
        mode = rr.getSafetyMode()
        if mode not in OK_SAFETY_MODES:
            raise RuntimeError(f'robot stopped (safety mode {mode})')
        if arrived():
            return
        time.sleep(0.02)
    raise RuntimeError('timeout waiting for the move to finish')


# Moves are sent asynchronously and polled, because a blocking ur_rtde call
# would delay Ctrl+C until the move has finished.
def move_j(rc, rr, q):
    if not rc.moveJ(q, SPEED_J, ACC_J, True):
        raise RuntimeError('moveJ rejected')
    wait_for(rr, lambda: joints_arrived(rr, q))


def move_l(rc, rr, pose):
    if not rc.moveL(pose, SPEED_L, ACC_L, True):
        raise RuntimeError('moveL rejected')
    wait_for(rr, lambda: pose_arrived(rr, pose))


def main():
    ip = sys.argv[1] if len(sys.argv) > 1 else '192.168.1.254'
    rc = RTDEControlInterface(ip)
    rr = RTDEReceiveInterface(ip)
    try:
        q_start = rr.getActualQ()
        q_nudge = list(q_start)
        q_nudge[0] += 0.2                       # rad

        input('Enter to start (e-stop in reach)... ')
        move_j(rc, rr, q_nudge)
        p_low = rr.getActualTCPPose()           # [x, y, z, rx, ry, rz], base frame
        p_high = list(p_low)
        p_high[2] += 0.05                       # 5 cm up
        move_l(rc, rr, p_high)
        move_l(rc, rr, p_low)
        move_j(rc, rr, q_start)
        print('demo finished')
    except KeyboardInterrupt:
        print('interrupted')
    except RuntimeError as exc:
        print(f'stopped: {exc}')
    finally:
        for stop, decel in ((rc.stopL, 10.0), (rc.stopJ, 2.0)):
            try:
                stop(decel)
            except Exception:
                pass
        try:
            rc.stopScript()
        except Exception:
            pass


if __name__ == '__main__':
    main()