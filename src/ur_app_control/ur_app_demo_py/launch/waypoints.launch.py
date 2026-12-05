"""Run the ur_rtde waypoints node, optionally with RViz showing the robot.

    ros2 launch ur_app_demo waypoints.launch.py robot_ip:=<ip> threshold:=<N, e.g. 5.0>
    ros2 launch ur_app_demo waypoints.launch.py robot_ip:=<ip> force_stop:=false

The force sensor comes from arduino_bridge.launch.py, started separately.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ip = LaunchConfiguration("robot_ip")

    view = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ur_app_demo"), "launch", "view_rtde.launch.py"])),
        launch_arguments={"robot_ip": robot_ip}.items(),
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    waypoints = Node(
        package="ur_app_demo",
        executable="waypoints",
        name="waypoint_move",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "robot_ip": robot_ip,
            "force_stop": ParameterValue(
                LaunchConfiguration("force_stop"), value_type=bool),
            "threshold": ParameterValue(
                LaunchConfiguration("threshold"), value_type=float),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", default_value="192.168.1.254"),
        DeclareLaunchArgument("force_stop", default_value="true"),
        DeclareLaunchArgument("threshold", default_value="-1.0",
                              description="N, required when force_stop is true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        view,
        waypoints,
    ])
