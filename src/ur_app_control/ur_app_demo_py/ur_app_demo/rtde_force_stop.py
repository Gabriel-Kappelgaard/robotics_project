"""Move up 5 cm and back with ur_rtde; stop at /arduino_analog >= threshold."""
import math
import time

import rclpy
from rclpy.node import Node
from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface
from std_msgs.msg import Int32

OK_SAFETY_MODES = (1, 2)    # NORMAL, REDUCED (UR safety-mode enum, from memory)
ARRIVE_POS_M = 0.002
ARRIVE_SPEED_MS = 0.002
ROBOT_STALE_S = 0.2


class RtdeForceStop(Node):
    def __init__(self):
        super().__init__('rtde_force_stop')
        self.declare_parameter('robot_ip', '192.168.1.254')
        self.declare_parameter('threshold', -1)      # required, no safe default
        self.declare_parameter('hysteresis', 50)
        self.declare_parameter('speed', 0.05)        # m/s
        self.declare_parameter('accel', 0.1)         # m/s^2
        self.declare_parameter('decel', 2.0)         # m/s^2, used by stopL
        self.declare_parameter('stale_s', 0.5)       # force signal timeout
        ip = self.get_parameter('robot_ip').value
        self.thr = self.get_parameter('threshold').value
        self.hyst = self.get_parameter('hysteresis').value
        self.speed = self.get_parameter('speed').value
        self.acc = self.get_parameter('accel').value
        self.decel = self.get_parameter('decel').value
        self.stale = self.get_parameter('stale_s').value
        if self.thr < 0:
            raise ValueError('set it: --ros-args -p threshold:=<value>')

        self.rc = RTDEControlInterface(ip)
        self.rr = RTDEReceiveInterface(ip)
        low = self.rr.getActualTCPPose()
        high = list(low)
        high[2] += 0.05
        self.waypoints = [high, low]
        self.idx = 0

        self.force = None
        self.t_force = 0.0
        self._last_rt = None
        self._t_rt = time.monotonic()
        self.state = 'WAIT'      # WAIT, MOVING, STOPPED, DONE, FAULT
        self.create_subscription(Int32, 'arduino_analog', self._on_force, 10)
        self.create_timer(0.02, self._tick)
        self.get_logger().info('waiting for /arduino_analog')

    # ---- checks --------------------------------------------------------
    def _fresh(self):
        if self.force is None:
            return False
        return time.monotonic() - self.t_force <= self.stale

    def _below_restart(self):
        return self._fresh() and self.force < self.thr - self.hyst

    def _robot_ok(self):
        if not (self.rc.isConnected() and self.rr.isConnected()):
            return False
        now, rt = time.monotonic(), self.rr.getTimestamp()
        if rt != self._last_rt:
            self._last_rt, self._t_rt = rt, now
        if now - self._t_rt > ROBOT_STALE_S:
            return False
        return self.rr.getSafetyMode() in OK_SAFETY_MODES

    def _arrived(self):
        tgt = self.waypoints[self.idx]
        pos = self.rr.getActualTCPPose()
        vel = self.rr.getActualTCPSpeed()
        near = math.dist(pos[:3], tgt[:3]) < ARRIVE_POS_M
        still = math.hypot(*vel[:3]) < ARRIVE_SPEED_MS
        return near and still

    # ---- actions -------------------------------------------------------
    def _start_move(self):
        if not self.rc.moveL(self.waypoints[self.idx], self.speed, self.acc, True):
            self._fault('moveL command rejected')
            return
        self.state = 'MOVING'

    def _stop(self, why):
        self.rc.stopL(self.decel)
        self.state = 'STOPPED'
        self.get_logger().warn(f'stopped: {why} (force={self.force})')

    def _fault(self, why):
        try:
            self.rc.stopL(self.decel)
        except Exception:
            pass
        self.state = 'FAULT'
        self.get_logger().error(f'FAULT: {why}; restart the node to continue')

    # ---- callbacks -----------------------------------------------------
    def _on_force(self, msg):
        self.force, self.t_force = msg.data, time.monotonic()
        # Stop here, not in the timer, to save up to one timer period.
        if self.state == 'MOVING' and self.force >= self.thr:
            self._stop('force over threshold')

    def _tick(self):
        if self.state in ('DONE', 'FAULT'):
            return
        if not self._robot_ok():
            self._fault('robot link lost or safety state not normal')
            return
        if self.state == 'MOVING':
            if not self._fresh():
                self._stop('force signal stale')
            elif self._arrived():
                self.idx += 1
                if self.idx < len(self.waypoints):
                    self._start_move()
                else:
                    self.state = 'DONE'
                    self.get_logger().info('done')
        elif self._below_restart():      # WAIT or STOPPED
            if self.state == 'STOPPED':
                self.get_logger().info('force cleared, resuming')
            self._start_move()


def main():
    rclpy.init()
    node = RtdeForceStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.rc.stopL(node.decel)
            node.rc.stopScript()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()