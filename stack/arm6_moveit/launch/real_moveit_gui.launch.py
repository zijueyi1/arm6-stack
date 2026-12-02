#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: MIT

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg
from srdfdom.srdf import SRDF


def make_static_virtual_joint_tfs(moveit_config):
    nodes = []
    name_counter = 0

    for xml_contents in moveit_config.robot_description_semantic.values():
        srdf = SRDF.from_xml_string(xml_contents)
        for virtual_joint in srdf.virtual_joints:
            nodes.append(
                Node(
                    package="tf2_ros",
                    executable="static_transform_publisher",
                    name=f"static_transform_publisher{name_counter}",
                    output="log",
                    arguments=[
                        "--frame-id",
                        virtual_joint.parent_frame,
                        "--child-frame-id",
                        virtual_joint.child_link,
                    ],
                )
            )
            name_counter += 1

    return nodes


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "transport",
            default_value="fdcanusb",
            description="Moteus transport used by the real robot description",
        ),
        DeclareLaunchArgument(
            "can_interface",
            default_value="can0",
            description="SocketCAN interface used by the real controller launch",
        ),
        DeclareLaunchArgument(
            "fdcanusb_path",
            default_value="/dev/fdcanusb",
            description="fdcanusb serial device path used by the real robot description",
        ),
        DeclareLaunchArgument(
            "control_mode",
            default_value="passthrough",
            description="Kept for compatibility with the real robot xacro",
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
            description="Keep robot description aligned with real_control.launch.py",
        ),
        DeclareLaunchArgument(
            "stale_after_s",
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
            "publish_frequency",
            default_value="100.0",
            description="robot_state_publisher maximum TF publish frequency",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("arm6_moveit"),
                    "config",
                    "moveit.rviz",
                ]
            ),
        ),
        DeclareBooleanLaunchArg("use_rviz", default_value=True),
        DeclareBooleanLaunchArg("allow_trajectory_execution", default_value=True),
        DeclareBooleanLaunchArg("publish_monitored_planning_scene", default_value=True),
        DeclareLaunchArgument("capabilities", default_value=""),
        DeclareLaunchArgument("disable_capabilities", default_value=""),
    ]

    transport = LaunchConfiguration("transport")
    can_interface = LaunchConfiguration("can_interface")
    fdcanusb_path = LaunchConfiguration("fdcanusb_path")
    control_mode = LaunchConfiguration("control_mode")
    read_timeout_ms = LaunchConfiguration("read_timeout_ms")
    poll_grace_ms = LaunchConfiguration("poll_grace_ms")
    final_wait_ms = LaunchConfiguration("final_wait_ms")
    startup_query_attempts = LaunchConfiguration("startup_query_attempts")
    startup_query_sleep_ms = LaunchConfiguration("startup_query_sleep_ms")
    query_feedback_on_write = LaunchConfiguration("query_feedback_on_write")
    stale_after_s = LaunchConfiguration("stale_after_s")
    kp_des = LaunchConfiguration("kp_des")
    kd_des = LaunchConfiguration("kd_des")
    max_torque = LaunchConfiguration("max_torque")
    grav_k2 = LaunchConfiguration("grav_k2")
    grav_k3 = LaunchConfiguration("grav_k3")
    initial_positions_file = LaunchConfiguration("initial_positions_file")

    moveit_config = (
        MoveItConfigsBuilder("arm6", package_name="arm6_moveit")
        .robot_description(
            file_path="config/arm6.real.urdf.xacro",
            mappings={
                "can_interface": can_interface,
                "transport": transport,
                "fdcanusb_path": fdcanusb_path,
                "control_mode": control_mode,
                "read_timeout_ms": read_timeout_ms,
                "poll_grace_ms": poll_grace_ms,
                "final_wait_ms": final_wait_ms,
                "startup_query_attempts": startup_query_attempts,
                "startup_query_sleep_ms": startup_query_sleep_ms,
                "query_feedback_on_write": query_feedback_on_write,
                "stale_after_s": stale_after_s,
                "kp_des": kp_des,
                "kd_des": kd_des,
                "max_torque": max_torque,
                "grav_k2": grav_k2,
                "grav_k3": grav_k3,
                "initial_positions_file": initial_positions_file,
            },
        )
        .to_moveit_configs()
    )

    should_publish = LaunchConfiguration("publish_monitored_planning_scene")
    move_group_configuration = {
        "publish_robot_description_semantic": True,
        "allow_trajectory_execution": LaunchConfiguration("allow_trajectory_execution"),
        "capabilities": ParameterValue(LaunchConfiguration("capabilities"), value_type=str),
        "disable_capabilities": ParameterValue(
            LaunchConfiguration("disable_capabilities"), value_type=str
        ),
        "publish_planning_scene": should_publish,
        "publish_geometry_updates": should_publish,
        "publish_state_updates": should_publish,
        "publish_transforms_updates": should_publish,
        "monitor_dynamics": False,
    }

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            {"publish_frequency": LaunchConfiguration("publish_frequency")},
        ],
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            move_group_configuration,
            {"start_state_max_bounds_error": 0.1},
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription(
        declared_arguments
        + make_static_virtual_joint_tfs(moveit_config)
        + [
            robot_state_publisher,
            move_group,
            rviz,
        ]
    )
