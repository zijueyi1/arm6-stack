#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "joy_dev",
            default_value="/dev/input/js0",
            description="Linux joystick device path",
        ),
        DeclareLaunchArgument(
            "joy_deadzone",
            default_value="0.5",
            description="Deadzone used by joy_node",
        ),
        DeclareLaunchArgument(
            "joy_autorepeat_rate",
            default_value="20.0",
            description="Joy message autorepeat rate",
        ),
        DeclareLaunchArgument(
            "joy_coalesce_interval_ms",
            default_value="1",
            description="Joy event coalesce interval in milliseconds",
        ),
        DeclareLaunchArgument(
            "linear_step",
            default_value="0.0005",
            description="Linear step per control cycle",
        ),
        DeclareLaunchArgument(
            "cartesian_kp",
            default_value="4.0",
            description="Cartesian position servo gain",
        ),
        DeclareLaunchArgument(
            "max_joint_acc",
            default_value="0.2",
            description="Joint acceleration limit",
        ),
        DeclareLaunchArgument(
            "orientation_kp",
            default_value="5.0",
            description="Cartesian orientation lock gain",
        ),
        DeclareLaunchArgument(
            "stop_decel_time",
            default_value="0.15",
            description="Stop transition time",
        ),
        DeclareLaunchArgument(
            "stop_final_vel",
            default_value="0.015",
            description="Stop transition final velocity threshold",
        ),
        DeclareLaunchArgument(
            "gripper_open_position",
            default_value="0.0",
            description="Gripper open position",
        ),
        DeclareLaunchArgument(
            "gripper_close_position",
            default_value="-2.0",
            description="Gripper close position",
        ),
        DeclareLaunchArgument(
            "gripper_torque",
            default_value="0.1",
            description="Gripper torque",
        ),
        DeclareLaunchArgument(
            "joy_debug",
            default_value="false",
            description="Print raw joystick axis debug logs",
        ),
        DeclareLaunchArgument(
            "gripper_debug",
            default_value="true",
            description="Print gripper button and publish debug logs",
        ),
    ]

    joy_dev = LaunchConfiguration("joy_dev")
    joy_deadzone = LaunchConfiguration("joy_deadzone")
    joy_autorepeat_rate = LaunchConfiguration("joy_autorepeat_rate")
    joy_coalesce_interval_ms = LaunchConfiguration("joy_coalesce_interval_ms")
    linear_step = LaunchConfiguration("linear_step")
    cartesian_kp = LaunchConfiguration("cartesian_kp")
    max_joint_acc = LaunchConfiguration("max_joint_acc")
    orientation_kp = LaunchConfiguration("orientation_kp")
    stop_decel_time = LaunchConfiguration("stop_decel_time")
    stop_final_vel = LaunchConfiguration("stop_final_vel")
    gripper_open_position = LaunchConfiguration("gripper_open_position")
    gripper_close_position = LaunchConfiguration("gripper_close_position")
    gripper_torque = LaunchConfiguration("gripper_torque")
    joy_debug = LaunchConfiguration("joy_debug")
    gripper_debug = LaunchConfiguration("gripper_debug")

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        arguments=[
            "--ros-args",
            "--log-level",
            "warn",
        ],
        parameters=[
            {
                "dev": joy_dev,
                "deadzone": joy_deadzone,
                "autorepeat_rate": joy_autorepeat_rate,
                "coalesce_interval_ms": joy_coalesce_interval_ms,
            }
        ],
    )

    joy_controller = Node(
        package="arm6_ctrl",
        executable="joy_stick_controller2",
        output="screen",
        arguments=[
            "--ros-args",
            "--log-level",
            "info",
        ],
        parameters=[
            {
                "linear_step": linear_step,
                "cartesian_kp": cartesian_kp,
                "max_joint_acc": max_joint_acc,
                "orientation_kp": orientation_kp,
                "stop_decel_time": stop_decel_time,
                "stop_final_vel": stop_final_vel,
                "gripper_open_position": gripper_open_position,
                "gripper_close_position": gripper_close_position,
                "gripper_torque": gripper_torque,
                "joy_debug": joy_debug,
                "gripper_debug": gripper_debug,
            }
        ],
    )

    return LaunchDescription(
        declared_arguments
        + [
            SetEnvironmentVariable("ROS_LOG_DIR", "/tmp/ros-logs"),
            SetEnvironmentVariable("ROS_HOME", "/tmp/ros-home"),
            joy_node,
            joy_controller,
        ]
    )
