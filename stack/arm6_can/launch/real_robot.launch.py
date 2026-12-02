#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: MIT

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "transport",
            default_value="fdcanusb",
            description="Moteus transport used by the real hardware",
        ),
        DeclareLaunchArgument(
            "can_interface",
            default_value="can0",
            description="SocketCAN interface used by arm6_hw",
        ),
        DeclareLaunchArgument(
            "fdcanusb_path",
            default_value="/dev/fdcanusb",
            description="fdcanusb serial device path used when transport:=fdcanusb",
        ),
        DeclareLaunchArgument(
            "control_mode",
            default_value="passthrough",
            description="Kept for compatibility; real hardware uses passthrough position mode",
        ),
        DeclareLaunchArgument(
            "read_timeout_ms",
            default_value="50.0",
            description="Minimum wait for expected moteus feedback frames",
        ),
        DeclareLaunchArgument(
            "poll_grace_ms",
            default_value="2.0",
            description="Extra wait after each received moteus feedback frame",
        ),
        DeclareLaunchArgument(
            "final_wait_ms",
            default_value="0.05",
            description="Final drain wait after a moteus transport cycle",
        ),
        DeclareLaunchArgument(
            "startup_query_attempts",
            default_value="5",
            description="Number of closed-loop feedback checks before hardware activation",
        ),
        DeclareLaunchArgument(
            "startup_query_sleep_ms",
            default_value="20.0",
            description="Delay between startup feedback checks",
        ),
        DeclareLaunchArgument(
            "query_feedback_on_write",
            default_value="true",
            description="Ask moteus to reply to each position command and update ROS state from it",
        ),
        DeclareLaunchArgument(
            "feedback_stale_timeout_s",
            default_value="0.2",
            description="Fallback read query timeout if write-side feedback stops arriving",
        ),
        DeclareLaunchArgument(
            "kp_des",
            default_value="2600.0",
            description="Desired output-shaft proportional gain",
        ),
        DeclareLaunchArgument(
            "kd_des",
            default_value="30.0",
            description="Desired output-shaft derivative gain",
        ),
        DeclareLaunchArgument(
            "max_torque",
            default_value="15.0",
            description="Maximum torque limit sent to moteus",
        ),
        DeclareLaunchArgument(
            "grav_k2",
            default_value="1.35",
            description="Dynamic gravity compensation coefficient for Joint2",
        ),
        DeclareLaunchArgument(
            "grav_k3",
            default_value="0.30",
            description="Dynamic gravity compensation coefficient for Joint3",
        ),
        DeclareLaunchArgument(
            "initial_positions_file",
            default_value="initial_positions.yaml",
            description="Initial joint positions YAML used by the real robot xacro",
        ),
        DeclareLaunchArgument(
            "move_to_home_on_start",
            default_value="true",
            description="Send a startup trajectory that moves every joint to the home position",
        ),
        DeclareLaunchArgument(
            "home_positions",
            default_value="0,0,0,0,0,0",
            description="Comma-separated home joint positions in radians, Joint1..Joint6",
        ),
        DeclareLaunchArgument(
            "home_move_duration_s",
            default_value="5.0",
            description="Seconds for the startup move-to-home trajectory",
        ),
        DeclareLaunchArgument(
            "home_server_timeout_s",
            default_value="20.0",
            description="Seconds to wait for the arm trajectory action server",
        ),
        DeclareLaunchArgument(
            "home_result_timeout_s",
            default_value="30.0",
            description="Seconds to wait for the startup home trajectory to finish",
        ),
        DeclareBooleanLaunchArg("use_rviz", default_value=True),
    ]

    launch_arguments = {
        "transport": LaunchConfiguration("transport"),
        "can_interface": LaunchConfiguration("can_interface"),
        "fdcanusb_path": LaunchConfiguration("fdcanusb_path"),
        "control_mode": LaunchConfiguration("control_mode"),
        "read_timeout_ms": LaunchConfiguration("read_timeout_ms"),
        "poll_grace_ms": LaunchConfiguration("poll_grace_ms"),
        "final_wait_ms": LaunchConfiguration("final_wait_ms"),
        "startup_query_attempts": LaunchConfiguration("startup_query_attempts"),
        "startup_query_sleep_ms": LaunchConfiguration("startup_query_sleep_ms"),
        "query_feedback_on_write": LaunchConfiguration("query_feedback_on_write"),
        "feedback_stale_timeout_s": LaunchConfiguration("feedback_stale_timeout_s"),
        "kp_des": LaunchConfiguration("kp_des"),
        "kd_des": LaunchConfiguration("kd_des"),
        "max_torque": LaunchConfiguration("max_torque"),
        "grav_k2": LaunchConfiguration("grav_k2"),
        "grav_k3": LaunchConfiguration("grav_k3"),
        "initial_positions_file": LaunchConfiguration("initial_positions_file"),
        "move_to_home_on_start": LaunchConfiguration("move_to_home_on_start"),
        "home_positions": LaunchConfiguration("home_positions"),
        "home_move_duration_s": LaunchConfiguration("home_move_duration_s"),
        "home_server_timeout_s": LaunchConfiguration("home_server_timeout_s"),
        "home_result_timeout_s": LaunchConfiguration("home_result_timeout_s"),
    }

    real_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("arm6_can"),
                    "launch",
                    "real_control.launch.py",
                ]
            )
        ),
        launch_arguments=launch_arguments.items(),
    )

    real_moveit_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("arm6_moveit"),
                    "launch",
                    "real_moveit_gui.launch.py",
                ]
            )
        ),
        launch_arguments={
            **launch_arguments,
            "use_rviz": LaunchConfiguration("use_rviz"),
        }.items(),
    )

    return LaunchDescription(
        declared_arguments
        + [
            real_control,
            real_moveit_gui,
        ]
    )
