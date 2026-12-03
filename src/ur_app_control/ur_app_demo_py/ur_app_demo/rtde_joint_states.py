import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rtde_receive import RTDEReceiveInterface

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']


class RtdeJointStates(Node):
    def __init__(self):
        super().__init__('rtde_joint_states')
        self.declare_parameter('robot_ip', '127.0.0.1')
        ip = self.get_parameter('robot_ip').value
        self.rtde = RTDEReceiveInterface(ip)
        self.get_logger().info(f'connected to {ip}')
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_timer(0.02, self.tick)

    def tick(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = list(self.rtde.getActualQ())
        self.pub.publish(msg)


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