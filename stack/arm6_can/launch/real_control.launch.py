#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: MIT

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def check_can_interface(context):
    transport = LaunchConfiguration("transport").perform(context)
    if transport == "fdcanusb":
        fdcanusb_path = LaunchConfiguration("fdcanusb_path").perform(context)
        if not fdcanusb_path:
            return []
        try:
            with open(fdcanusb_path, "rb"):
                pass
        except FileNotFoundError as exc:
            raise RuntimeError(
                f"fdcanusb device '{fdcanusb_path}' does not exist. "
                "Check /dev/fdcanusb, /dev/ttyACM*, or pass fdcanusb_path:=..."
            ) from exc
        except PermissionError as exc:
            raise RuntimeError(
                f"No permission to open fdcanusb device '{fdcanusb_path}'. "
                "Add the user to dialout or adjust udev permissions."
            ) from exc
        return []

    if transport != "socketcan":
        raise RuntimeError(
            f"Unsupported Moteus transport '{transport}'. Expected 'socketcan' or 'fdcanusb'."
        )

    can_interface = LaunchConfiguration("can_interface").perform(context)
    net_path = f"/sys/class/net/{can_interface}"
    flags_path = f"{net_path}/flags"
    mtu_path = f"{net_path}/mtu"

    bringup_commands = (
        f"sudo ip link set {can_interface} down\n"
        f"sudo ip link set {can_interface} type can bitrate 1000000 dbitrate 5000000 fd on\n"
        f"sudo ip link set {can_interface} txqueuelen 5000\n"
        f"sudo ip link set {can_interface} up"
    )

    try:
        with open(flags_path, "r", encoding="utf-8") as flags_file:
            flags = int(flags_file.read().strip(), 16)
    except FileNotFoundError as exc:
        raise RuntimeError(
            f"SocketCAN interface '{can_interface}' does not exist. "
            "Create/configure it before starting real_control.launch.py."
        ) from exc

    try:
        with open(mtu_path, "r", encoding="utf-8") as mtu_file:
            mtu = int(mtu_file.read().strip())
    except FileNotFoundError as exc:
        raise RuntimeError(
            f"Cannot read MTU for SocketCAN interface '{can_interface}'."
        ) from exc

    if not (flags & 0x1):
        raise RuntimeError(
            f"SocketCAN interface '{can_interface}' is DOWN. Bring it up first:\n"
            f"{bringup_commands}"
        )

    if mtu < 72:
        raise RuntimeError(
            f"SocketCAN interface '{can_interface}' is not configured for CAN-FD "
            f"(current mtu={mtu}, expected 72). Configure it first:\n"
            f"{bringup_commands}"
        )

    return []


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "transport",
            default_value="fdcanusb",
            description="Moteus transport: fdcanusb or socketcan",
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
            "controller_manager_timeout",
            default_value="10.0",
            description="Seconds for controller spawners to wait for controller_manager",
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
    ]

    can_interface = LaunchConfiguration("can_interface")
    transport = LaunchConfiguration("transport")
    fdcanusb_path = LaunchConfiguration("fdcanusb_path")
    control_mode = LaunchConfiguration("control_mode")
    read_timeout_ms = LaunchConfiguration("read_timeout_ms")
    poll_grace_ms = LaunchConfiguration("poll_grace_ms")
    final_wait_ms = LaunchConfiguration("final_wait_ms")
    startup_query_attempts = LaunchConfiguration("startup_query_attempts")
    startup_query_sleep_ms = LaunchConfiguration("startup_query_sleep_ms")
    query_feedback_on_write = LaunchConfiguration("query_feedback_on_write")
    feedback_stale_timeout_s = LaunchConfiguration("feedback_stale_timeout_s")
    kp_des = LaunchConfiguration("kp_des")
    kd_des = LaunchConfiguration("kd_des")
    max_torque = LaunchConfiguration("max_torque")
    grav_k2 = LaunchConfiguration("grav_k2")
    grav_k3 = LaunchConfiguration("grav_k3")
    initial_positions_file = LaunchConfiguration("initial_positions_file")
    controller_manager_timeout = LaunchConfiguration("controller_manager_timeout")
    move_to_home_on_start = LaunchConfiguration("move_to_home_on_start")
    home_positions = LaunchConfiguration("home_positions")
    home_move_duration_s = LaunchConfiguration("home_move_duration_s")
    home_server_timeout_s = LaunchConfiguration("home_server_timeout_s")
    home_result_timeout_s = LaunchConfiguration("home_result_timeout_s")

    real_robot_xacro = PathJoinSubstitution(
        [
            FindPackageShare("arm6_moveit"),
            "config",
            "arm6.real.urdf.xacro",
        ]
    )
    ros2_controllers_path = PathJoinSubstitution(
        [
            FindPackageShare("arm6_moveit"),
            "config",
            "ros2_controllers.yaml",
        ]
    )

    robot_description = {
        "robot_description": Command(
            [
                PathJoinSubstitution([FindExecutable(name="xacro")]),
                " ",
                real_robot_xacro,
                " ",
                "can_interface:=",
                can_interface,
                " ",
                "transport:=",
                transport,
                " ",
                "fdcanusb_path:=",
                fdcanusb_path,
                " ",
                "control_mode:=",
                control_mode,
                " ",
                "read_timeout_ms:=",
                read_timeout_ms,
                " ",
                "poll_grace_ms:=",
                poll_grace_ms,
                " ",
                "final_wait_ms:=",
                final_wait_ms,
                " ",
                "startup_query_attempts:=",
                startup_query_attempts,
                " ",
                "startup_query_sleep_ms:=",
                startup_query_sleep_ms,
                " ",
                "query_feedback_on_write:=",
                query_feedback_on_write,
                " ",
                "feedback_stale_timeout_s:=",
                feedback_stale_timeout_s,
                " ",
                "kp_des:=",
                kp_des,
                " ",
                "kd_des:=",
                kd_des,
                " ",
                "max_torque:=",
                max_torque,
                " ",
                "grav_k2:=",
                grav_k2,
                " ",
                "grav_k3:=",
                grav_k3,
                " ",
                "initial_positions_file:=",
                initial_positions_file,
            ]
        )
    }

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            robot_description,
            ros2_controllers_path,
        ],
        output="screen",
        additional_env={"RCUTILS_LOGGING_BUFFERED_STREAM": "1"},
        arguments=["--ros-args", "--log-level", "warn"],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            controller_manager_timeout,
        ],
        output="screen",
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm6_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            controller_manager_timeout,
        ],
        output="screen",
    )

    velocity_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm6_velocity_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            controller_manager_timeout,
        ],
        output="screen",
    )

    home_position_client = Node(
        package="arm6_can",
        executable="home_position_client",
        name="arm6_home_position_client",
        output="screen",
        parameters=[
            {
                "controller_name": "arm6_controller",
                "joint_names": ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"],
                "home_positions": home_positions,
                "move_duration_s": home_move_duration_s,
                "server_timeout_s": home_server_timeout_s,
                "result_timeout_s": home_result_timeout_s,
            }
        ],
        condition=IfCondition(move_to_home_on_start),
    )

    move_home_after_controller_start = RegisterEventHandler(
        OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[home_position_client],
        )
    )

    return LaunchDescription(
        declared_arguments
        + [
            OpaqueFunction(function=check_can_interface),
            ros2_control_node,
            joint_state_broadcaster_spawner,
            arm_controller_spawner,
            velocity_controller_spawner,
            move_home_after_controller_start,
        ]
    )
