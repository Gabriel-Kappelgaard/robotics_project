"""Publish UR joint states read over RTDE (ur_rtde) as /joint_states."""
import time

import rclpy
from rclpy.node import Node
from rtde_receive import RTDEReceiveInterface
from sensor_msgs.msg import JointState

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
STALE_S = 0.2   # robot timestamp frozen this long -> link is dead
RETRY_S = 2.0   # pause between reconnect attempts


class RtdeJointStates(Node):
    def __init__(self):
        super().__init__('rtde_joint_states')
        self.declare_parameter('robot_ip', '192.168.1.254')
        self._ip = self.get_parameter('robot_ip').value
        self._rtde = None
        self._last_rt = None
        self._t_rt = 0.0
        self._next_try = 0.0
        self._pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_timer(0.02, self._tick)

    def _connect(self):
        try:
            self._rtde = RTDEReceiveInterface(self._ip)
        except Exception as exc:
            self._rtde = None
            self.get_logger().warn(f'RTDE connect failed: {exc}')
            return
        self._last_rt, self._t_rt = None, time.monotonic()
        self.get_logger().info(f'connected to {self._ip}')

    def _tick(self):
        now = time.monotonic()
        if self._rtde is None:
            if now >= self._next_try:
                self._next_try = now + RETRY_S
                self._connect()
            return
        # ur_rtde keeps returning the last values if the link dies, so watch
        # the robot's own timestamp instead of trusting the data blindly.
        rt = self._rtde.getTimestamp()
        if rt != self._last_rt:
            self._last_rt, self._t_rt = rt, now
        if now - self._t_rt > STALE_S or not self._rtde.isConnected():
            self.get_logger().warn('RTDE data stale, reconnecting')
            self._rtde = None
            self._next_try = now + RETRY_S
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = list(self._rtde.getActualQ())
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = RtdeJointStates()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()