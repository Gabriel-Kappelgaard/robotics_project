import sys, time, rclpy
sys.path.insert(0, sys.argv[1]); from rtde_receive import sq, robot_now
from std_msgs.msg import Int32
rclpy.init(); n = rclpy.create_node("fake_arduino")
pc, pr = n.create_publisher(Int32, "arduino_force", 10), n.create_publisher(Int32, "arduino_force_raw", 10)
def tick():
    c = 1000 * sq(robot_now()); pc.publish(Int32(data=c)); pr.publish(Int32(data=c + 500))
n.create_timer(1 / 80, tick); rclpy.spin(n)
