import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'pb_rotate_to_angle_client'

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
    description='Interactive rotate_to_angle client with /gimbal_telec_state handshake',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rotate_angle_client = pb_rotate_to_angle_client.rotate_angle_client:main',
        ],
    },
)
