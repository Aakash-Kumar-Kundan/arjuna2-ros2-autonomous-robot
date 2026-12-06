from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'robot_communication'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('robot_communication/launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('robot_communication/config/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Newrro Tech',
    maintainer_email='info@newrro.in',
    description='Multi-robot communication and coordination package for Arjuna',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mutual_pose_avoidance = robot_communication.scripts.mutual_pose_avoidance:main',
            'visited_area_tracker = robot_communication.scripts.visited_area_tracker:main',
            'fleet_waypoint_coordinator = robot_communication.scripts.fleet_waypoint_coordinator:main',
        ],
    },
)
