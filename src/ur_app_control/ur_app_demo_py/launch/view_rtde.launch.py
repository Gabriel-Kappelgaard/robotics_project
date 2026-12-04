from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ip = LaunchConfiguration('robot_ip')
    ur_type = LaunchConfiguration('ur_type')
    desc_pkg = FindPackageShare('ur_description')

    urdf = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([desc_pkg, 'urdf', 'ur.urdf.xacro']),
        ' name:=ur ur_type:=', ur_type]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.254'),
        DeclareLaunchArgument('ur_type', default_value='ur5e'),
        Node(package='ur_app_demo', executable='rtde_joint_states',
             parameters=[{'robot_ip': robot_ip}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution(
                 [desc_pkg, 'rviz', 'view_robot.rviz'])]),
    ])