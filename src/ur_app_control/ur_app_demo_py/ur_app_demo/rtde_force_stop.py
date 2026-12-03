import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface


class RtdeForceStop(Node):
    def __init__(self):
        super().__init__('rtde_force_stop')
        self.declare_parameter('robot_ip', '192.168.1.254')
        self.declare_parameter('threshold', 500)     # placeholder, set to your units
        self.declare_parameter('hysteresis', 50)
        self.declare_parameter('speed', 0.05)        # m/s
        self.declare_parameter('accel', 0.1)         # m/s^2
        self.declare_parameter('decel', 2.0)         # m/s^2 for stopL
        self.declare_parameter('stale_s', 0.5)
        p = self.get_parameter
        ip = p('robot_ip').value
        self.thr = p('threshold').value
        self.hyst = p('hysteresis').value
        self.speed, self.acc = p('speed').value, p('accel').value
        self.decel, self.stale = p('decel').value, p('stale_s').value

        self.rc = RTDEControlInterface(ip)
        self.rr = RTDEReceiveInterface(ip)
        low = self.rr.getActualTCPPose()
        high = list(low)
        high[2] += 0.05
        self.waypoints = [high, low]
        self.idx = 0

        self.force = None
        self.t_force = 0.0
        self.state = 'WAIT'                          # WAIT, MOVING, STOPPED, DONE
        self.create_subscription(Int32, 'arduino_analog', self._on_force, 10)
        self.create_timer(0.02, self._tick)
        self.get_logger().info('waiting for /arduino_analog')

    def _on_force(self, msg):
        self.force = msg.data
        self.t_force = time.monotonic()

    def _force_ok(self):
        """True if the signal is fresh and below the (hysteresis-adjusted) limit."""
        if self.force is None or time.monotonic() - self.t_force > self.stale:
            return False
        limit = self.thr if self.state == 'MOVING' else self.thr - self.hyst
        return self.force < limit

    def _start_move(self):
        self.rc.moveL(self.waypoints[self.idx], self.speed, self.acc, True)  # async
        self.state = 'MOVING'

    def _at_target(self):
        cur = self.rr.getActualTCPPose()
        return math.dist(cur[:3], self.waypoints[self.idx][:3]) < 0.002

    def _tick(self):
        if self.state == 'DONE':
            return
        ok = self._force_ok()
        if self.state == 'WAIT':
            if ok:
                self._start_move()
        elif self.state == 'MOVING':
            if not ok:
                self.rc.stopL(self.decel)
                self.state = 'STOPPED'
                self.get_logger().warn(f'stopped (force={self.force})')
            elif self._at_target():
                self.idx += 1
                if self.idx >= len(self.waypoints):
                    self.state = 'DONE'
                    self.get_logger().info('done')
                else:
                    self._start_move()
        elif self.state == 'STOPPED':
            if ok:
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