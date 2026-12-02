#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: MIT

import math
import sys
from typing import Iterable, List

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint


DEFAULT_JOINT_NAMES = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]


def _duration_msg(seconds: float):
    whole_seconds = int(math.floor(seconds))
    nanoseconds = int(round((seconds - whole_seconds) * 1e9))
    return Duration(seconds=whole_seconds, nanoseconds=nanoseconds).to_msg()


def _parse_positions(raw_value, expected_count: int) -> List[float]:
    if isinstance(raw_value, str):
        items = [item.strip() for item in raw_value.replace(";", ",").split(",")]
        values = [float(item) for item in items if item]
    elif isinstance(raw_value, Iterable):
        values = [float(item) for item in raw_value]
    else:
        raise ValueError("home_positions must be a comma-separated string or numeric array")

    if len(values) != expected_count:
        raise ValueError(
            f"home_positions has {len(values)} values, expected {expected_count}"
        )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("home_positions must contain only finite values")
    return values


class HomePositionClient(Node):
    def __init__(self):
        super().__init__("arm6_home_position_client")
        self.declare_parameter("controller_name", "arm6_controller")
        self.declare_parameter("joint_names", DEFAULT_JOINT_NAMES)
        self.declare_parameter("home_positions", "0,0,0,0,0,0")
        self.declare_parameter("move_duration_s", 5.0)
        self.declare_parameter("server_timeout_s", 20.0)
        self.declare_parameter("result_timeout_s", 30.0)

        self.controller_name = self.get_parameter("controller_name").value
        self.joint_names = list(self.get_parameter("joint_names").value)
        self.home_positions = _parse_positions(
            self.get_parameter("home_positions").value, len(self.joint_names)
        )
        self.move_duration_s = float(self.get_parameter("move_duration_s").value)
        self.server_timeout_s = float(self.get_parameter("server_timeout_s").value)
        self.result_timeout_s = float(self.get_parameter("result_timeout_s").value)

        if self.move_duration_s <= 0.0:
            raise ValueError("move_duration_s must be > 0")
        if self.server_timeout_s <= 0.0:
            raise ValueError("server_timeout_s must be > 0")
        if self.result_timeout_s <= 0.0:
            raise ValueError("result_timeout_s must be > 0")

        action_name = f"/{self.controller_name}/follow_joint_trajectory"
        self.action_client = ActionClient(self, FollowJointTrajectory, action_name)

    def move_home(self) -> bool:
        self.get_logger().info(
            f"Waiting for {self.controller_name} FollowJointTrajectory action server"
        )
        if not self.action_client.wait_for_server(timeout_sec=self.server_timeout_s):
            self.get_logger().error(
                f"Timed out waiting for /{self.controller_name}/follow_joint_trajectory"
            )
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = self.home_positions
        point.velocities = [0.0] * len(self.joint_names)
        point.time_from_start = _duration_msg(self.move_duration_s)
        goal.trajectory.points = [point]

        self.get_logger().info(
            "Sending startup home trajectory: "
            f"{dict(zip(self.joint_names, self.home_positions))}, "
            f"duration={self.move_duration_s:.2f}s"
        )
        send_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
        if not send_future.done():
            self.get_logger().error("Timed out sending startup home goal")
            return False

        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Startup home goal was rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=self.result_timeout_s
        )
        if not result_future.done():
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=2.0)
            self.get_logger().error("Timed out waiting for startup home result")
            return False

        result = result_future.result().result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(
                f"Startup home trajectory failed: error_code={result.error_code}, "
                f"error_string='{result.error_string}'"
            )
            return False

        self.get_logger().info("Startup home trajectory completed")
        return True


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HomePositionClient()
        success = node.move_home()
        return 0 if success else 1
    except Exception as exc:
        if node is not None:
            node.get_logger().error(f"Startup home client failed: {exc}")
        else:
            print(f"Startup home client failed: {exc}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
