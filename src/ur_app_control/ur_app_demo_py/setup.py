from glob import glob

from setuptools import find_packages, setup
import os
from glob import glob



package_name = 'ur_app_demo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gabri',
    maintainer_email='gabriel@kappelgaard.com',
    description='Minimal pymoveit2 move demo for a UR5e',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'waypoints = ur_app_demo.waypoints:main',
            'arduino_bridge = ur_app_demo.arduino_bridge:main',
            'stop_on_force = ur_app_demo.stop_on_force:main',
            'rtde_joint_states = ur_app_demo.rtde_joint_states:main',
            'rtde_demo = ur_app_demo.rtde_demo:main',
            'rtde_force_stop = ur_app_demo.rtde_force_stop:main',
        ],
    },
)
