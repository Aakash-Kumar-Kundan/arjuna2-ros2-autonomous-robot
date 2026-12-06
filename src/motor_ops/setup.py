import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'motor_ops'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='samartha-s-newrro',
    maintainer_email='work@newrro.in',
    description='Arjuna Motor Controller Package',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'motor_node = motor_ops.motor_node:main',
            'check_TPR = motor_ops.interactive_calibration:main'
        ],
    },
)
