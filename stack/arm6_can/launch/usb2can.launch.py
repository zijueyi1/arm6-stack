#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: MIT

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='arm6_can',
            executable='usb2can_node',
            name='usb2can_node',
            arguments=['--ros-args', '--log-level', 'warn'],
            parameters=[{
                'interface': 'socketcan',
                'channel': 'can0',
                'motor_config_json': '{"1":30.0,"2":50.0,"3":50.0,"4":30.0,"5":30.0,"6":30.0,"7":30.0}',
                'enable_cycle_diagnostics': False
            }]
        )
    ])
