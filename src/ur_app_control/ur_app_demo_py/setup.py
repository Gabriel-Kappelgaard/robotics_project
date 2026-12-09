from glob import glob
from setuptools import find_packages, setup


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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gabri',
    maintainer_email='gabriel@kappelgaard.com',
    description='UR3e rod pick-and-insert over ur_rtde, with an Arduino force sensor and gripper',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'arduino_bridge = ur_app_demo.arduino_bridge:main',
            'rtde_joint_states = ur_app_demo.rtde_joint_states:main',
            'rtde_demo = ur_app_demo.rtde_demo:main',
        ],
    },
)
