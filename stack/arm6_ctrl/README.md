<!-- SPDX-License-Identifier: MIT -->

# arm6_ctrl

Operator-facing controller nodes for the arm. Each node is its own executable
and talks to MoveIt through `MoveGroupInterface`; none of them knows what bus
the joints are on.

| directory | executable | what it does |
|---|---|---|
| `trajectory/` | `joint_controller` | move to a named joint target |
| `trajectory/` | `pose_controller` | move to a cartesian pose |
| `teleop/` | `joy_stick_controller` | Xbox stick -> cartesian pose target |
| `teleop/` | `joy_stick_controller2` | Xbox stick -> damped Jacobian servo, no per-frame IK |
| `tcp/` | `tool_center_point_controller` | hold one point in space while the arm moves around it |
| `circle/` | `circle_controller` | circular path with time parameterisation |

`circle/circle_controller3.cpp` exists but has no `add_executable` line and is
not built. See `docs/layers.md`.

All of them assume the same three things, which is why they are one package:
the planning group is `arm6`, the joints are `Joint1..Joint6`, and the
controller that consumes their trajectories is `arm6_controller`.

## Build

```sh
# from the repository root, in the container (see docs/BUILD-NOTES.md)
colcon build --base-paths stack
source install/setup.bash
```

Requires MoveIt 2 at build time (`moveit_ros_planning_interface`,
`moveit_msgs`); `tools/make_image.sh` provides it.

## Run

Bring the CAN interface up first, then the stack:

```sh
sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can0 txqueuelen 5000
sudo ip link set can0 up
ros2 launch arm6_moveit demo.launch.py
```

Then, in a second terminal, pick one node:

```sh
ros2 run arm6_ctrl joy_stick_controller2
ros2 run arm6_ctrl tool_center_point_controller
```

The joystick mapping is documented at the top of
`src/teleop/joy_stick_controller2.cpp`: left stick translates, right stick Y
lifts, A switches to rotation, L3/R3 open and close the gripper, Start returns
home.
