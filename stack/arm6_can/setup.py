#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: MIT

from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'arm6_can'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Evan Yi',
    maintainer_email='evan.xuyi1@gmail.com',
    description='A dummy USB to CAN interface node for ROS2',
    license='Apache License 2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'home_position_client = arm6_can.home_position_client:main',
            'usb2can_node = arm6_can.usb2can_node:main',
        ],
    },
)
