import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'hexapod_arm'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'pyyaml', 'pyserial'],
    zip_safe=True,
    maintainer='Chiranthan P',
    maintainer_email='chiranthanp6@gmail.com',
    description='SO-ARM101 arm integration for the hexapod',
    license='MIT',
    entry_points={
        'console_scripts': [
            'arm_node = hexapod_arm.arm_node:main',
            'arm_calibrate = hexapod_arm.arm_calibrate:main',
            'webcam_node = hexapod_arm.webcam_node:main',
            'arm_xbox_teleop = hexapod_arm.arm_xbox_teleop:main',
            'vla_client = hexapod_arm.vla_client_node:main',
            'smolvla_client = hexapod_arm.smolvla_client_node:main',
            'episode_recorder = hexapod_arm.episode_recorder:main',
            'xbox360_usb_joy = hexapod_arm.xbox360_usb_joy:main',
            'joy_udp_receiver = hexapod_arm.joy_udp_receiver:main',
        ],
    },
)
