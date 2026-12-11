import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'mission_sequencer'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ros_ws',
    maintainer_email='ros_ws@example.com',
    description='One-shot mission script: waypoint 1 -> gimbal state -> rotate -> waypoint 2 -> gimbal state',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_sequencer = mission_sequencer.mission_sequencer:main',
            'fake_mission_stack = mission_sequencer.fake_mission_stack:main',
            'ghost_action_server = mission_sequencer.ghost_action_server:main',
        ],
    },
)
