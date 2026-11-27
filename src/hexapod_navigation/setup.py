import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'hexapod_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Lidar bringup, TF frames, and SLAM/Nav2 launch files',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'laser_odometry = hexapod_navigation.laser_odometry:main',
            'scan_filter = hexapod_navigation.scan_filter:main',
            'cmd_vel_mux = hexapod_navigation.cmd_vel_mux:main',
            'save_map = hexapod_navigation.save_map:main',
        ],
    },
)
