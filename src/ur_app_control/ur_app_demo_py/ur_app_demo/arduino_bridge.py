#!/usr/bin/env python3
"""Bridge between an Arduino (serial) and ROS 2.

Arduino -> ROS: lines "corrected,raw" (signed force in N): raw is published
    as Float32 on /arduino_force_raw; lines "ax,ay,az" (BNO055 accelerometer,
    m/s^2, ~100 Hz) as geometry_msgs/Vector3 on /arduino_accel; lines "echo_us"
    (HC-SR04 echo time, ~20 Hz) as Float32 on /arduino_distance_raw (us) and
    /arduino_distance (m) = dist_scale * echo_us + dist_offset
    (docs/C5_distance_sensor).
    The sketch's own corrected field is ignored: the correction is done here
    (docs/S1_fusion_demo):
        inertia   = -m * a_y_f                 -> /arduino_force_inertia (N)
        corrected = raw - inertia = raw + m * a_y_f   -> /arduino_force
    a_y_f = a_y through a causal 2nd-order Butterworth low-pass (lowpass_hz)
    and delayed by delay_s: removes the gripper vibration and matches the
    HX711's extra lag (fitted on S1's 100 % runs). Sign from
    docs/C2_imu_calibration (gauge axis = IMU -y).
    m = gripper_mass (+ rod_mass while the gripper is closed).
ROS -> Arduino: Int32 messages on /gripper_cmd are written as "G<value>\\n".
    G1 = close the gripper (holds the rod), G0 = open (empty).
One node owns the serial port, so both directions live here.
"""
from collections import deque

import rclpy
import serial
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from scipy.signal import butter, sosfilt, sosfilt_zi
from std_msgs.msg import Float32, Int32


ACC_HZ = 100.0   # rate of the sketch's "ax,ay,az" lines


class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('gripper_mass', 0.336)   # kg, docs/C3_gripper_mass
        self.declare_parameter('rod_mass', 0.060)       # kg, docs/C3_gripper_mass
        self.declare_parameter('lowpass_hz', 2.0)       # a_y low-pass, docs/S1_fusion_demo
        self.declare_parameter('delay_s', 0.04)         # extra a_y delay, docs/S1_fusion_demo
        self.declare_parameter('dist_scale', 1.7444e-4) # m/us (349 m/s), C5 2026-12-05, valid >= ~70 mm
        self.declare_parameter('dist_offset', 0.0)      # m, docs/C5_distance_sensor
        self._dist_scale = self.get_parameter('dist_scale').value
        self._dist_offset = self.get_parameter('dist_offset').value
        self._m_gripper = self.get_parameter('gripper_mass').value
        self._m_rod = self.get_parameter('rod_mass').value
        self._m = self._m_gripper
        self._sos = butter(2, self.get_parameter('lowpass_hz').value, fs=ACC_HZ, output='sos')
        self._zi = None   # filter state, set from the first a_y
        self._ay = deque(maxlen=round(self.get_parameter('delay_s').value * ACC_HZ) + 1)  # [0] = delayed
        self._ser = serial.Serial(
            self.get_parameter('port').value,
            self.get_parameter('baud').value,
            timeout=0)
        self._buf = b''
        self._pub = self.create_publisher(Float32, 'arduino_force', 10)
        self._pub_raw = self.create_publisher(Float32, 'arduino_force_raw', 10)
        self._pub_acc = self.create_publisher(Vector3, 'arduino_accel', 10)
        self._pub_inertia = self.create_publisher(Float32, 'arduino_force_inertia', 10)
        self._pub_dist = self.create_publisher(Float32, 'arduino_distance', 10)
        self._pub_dist_raw = self.create_publisher(Float32, 'arduino_distance_raw', 10)
        self.create_subscription(Int32, 'gripper_cmd', self._on_gripper_cmd, 10)
        self.create_timer(0.01, self._poll)

    def _on_gripper_cmd(self, msg):
        self._m = self._m_gripper + (self._m_rod if msg.data else 0.0)
        self._send(f'G{msg.data}\n')

    def _send(self, text):
        try:
            self._ser.write(text.encode())
        except serial.SerialException as e:
            self.get_logger().error(f'serial write failed: {e}')

    def _filter_ay(self, ay):
        if self._zi is None:
            self._zi = sosfilt_zi(self._sos) * ay   # start settled at the first value
        y, self._zi = sosfilt(self._sos, [ay], zi=self._zi)
        self._ay.append(y[0])

    def _poll(self):
        self._buf += self._ser.read(self._ser.in_waiting)
        while b'\n' in self._buf:
            line, self._buf = self._buf.split(b'\n', 1)
            try:
                v = [float(x) for x in line.split(b',')]
                if len(v) == 3:
                    self._pub_acc.publish(Vector3(x=v[0], y=v[1], z=v[2]))
                    self._filter_ay(v[1])
                    continue
                if len(v) == 1:
                    self._pub_dist_raw.publish(Float32(data=v[0]))
                    self._pub_dist.publish(Float32(data=self._dist_scale * v[0] + self._dist_offset))
                    continue
                _, raw = v
                inertia = -self._m * (self._ay[0] if self._ay else 0.0)
                corrected = raw - inertia
                self._pub.publish(Float32(data=corrected))
                self._pub_inertia.publish(Float32(data=inertia))
                self._pub_raw.publish(Float32(data=raw))
                self.get_logger().info(f'raw {raw:.2f} N, corrected {corrected:.2f} N, m {self._m:.3f} kg', throttle_duration_sec=1.0)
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
