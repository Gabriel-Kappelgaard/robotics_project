import sys

from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface

SPEED_J, ACC_J = 0.2, 0.2     # rad/s, rad/s^2
SPEED_L, ACC_L = 0.05, 0.1    # m/s, m/s^2


def main():
    ip = sys.argv[1] if len(sys.argv) > 1 else '192.168.1.254'
    rc = RTDEControlInterface(ip)
    rr = RTDEReceiveInterface(ip)
    try:
        q_start = rr.getActualQ()
        q_nudge = list(q_start)
        q_nudge[0] += 0.2                       # rad

        input('Enter to start (e-stop in reach)... ')
        rc.moveJ(q_nudge, SPEED_J, ACC_J)

        p_low = rr.getActualTCPPose()           # [x,y,z,rx,ry,rz], base frame
        p_high = list(p_low)
        p_high[2] += 0.05                       # 5 cm up
        rc.moveL(p_high, SPEED_L, ACC_L)
        rc.moveL(p_low, SPEED_L, ACC_L)
        rc.moveJ(q_start, SPEED_J, ACC_J)
    finally:
        rc.stopScript()


if __name__ == '__main__':
    main()