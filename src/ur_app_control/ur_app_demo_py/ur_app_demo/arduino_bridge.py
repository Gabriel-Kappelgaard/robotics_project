#!/usr/bin/env python3
"""Bridge between an Arduino (serial) and ROS 2.

Arduino -> ROS: lines "corrected,raw" (signed force in N) are published as
    Float32 on /arduino_force (corrected) and /arduino_force_raw (raw).
ROS -> Arduino: Int32 messages on /gripper_cmd are written as "G<value>\\n".
    G1 = close the gripper (holds the rod), G0 = open (empty). The sketch
    moves the gripper and switches the mass compensation.
ROS -> Arduino: any message on /force_tare (std_msgs/Empty) is written as
    "T\\n": the sketch zeroes the gauge (about 1 s, arm still).
One node owns the serial port, so both directions live here.
"""
import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import Empty, Float32, Int32


class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self._ser = serial.Serial(
            self.get_parameter('port').value,
            self.get_parameter('baud').value,
            timeout=0)
        self._buf = b''
        self._pub = self.create_publisher(Float32, 'arduino_force', 10)
        self._pub_raw = self.create_publisher(Float32, 'arduino_force_raw', 10)
        self.create_subscription(Int32, 'gripper_cmd', self._on_gripper_cmd, 10)
        self.create_subscription(Empty, 'force_tare', self._on_tare, 10)
        self.create_timer(0.01, self._poll)

    def _on_gripper_cmd(self, msg):
        self._send(f'G{msg.data}\n')

    def _on_tare(self, _msg):
        self._send('T\n')

    def _send(self, text):
        try:
            self._ser.write(text.encode())
        except serial.SerialException as e:
            self.get_logger().error(f'serial write failed: {e}')

    def _poll(self):
        self._buf += self._ser.read(self._ser.in_waiting)
        while b'\n' in self._buf:
            line, self._buf = self._buf.split(b'\n', 1)
            try:
                corrected, raw = (float(v) for v in line.split(b','))
                self._pub.publish(Float32(data=corrected))
                self._pub_raw.publish(Float32(data=raw))
                self.get_logger().info(f'published {line.strip()!r}', throttle_duration_sec=1.0)
            except ValueError:
                self.get_logger().warn(f'bad line: {line!r}')


def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
