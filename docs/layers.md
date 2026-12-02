# Package layering

One ROS 2 package per concern: a package is a directory boundary, so the
layering happens *inside* each one. A layer may call downwards and must never
call upwards; the arrows below are the only allowed direction.

## `arm6_hw` - the `ros2_control` system interface

```
system_interface/   lifecycle hooks: on_init .. on_cleanup, export_*_interfaces,
                    the pluginlib export. Owns the object graph, decides nothing.
  command/          what to put on the wire: position/velocity/hold/stop frames,
                    gripper frames, kp/kd scaling, feedforward torque
  feedback/         what came back: query assembly, per-joint state mapping,
                    seen/missing accounting, staleness, the read() verdict
  startup/          the gate between "configured" and "safe to activate":
                    the startup query loop and the abort reason
  transport/        the CAN-FD socket itself: open, send, poll, consume,
                    DLC rounding, POLLERR handling. No joint knowledge.
param_util          string parameter map -> typed values. No state.
```

Rules that keep this honest:

- `transport/` knows `mjbots::moteus::CanFdFrame` and nothing about joints. It
  must stay compilable on its own (see `tools/check_transport.sh`).
- `feedback/` and `command/` may not open a socket; they receive a transport.
- `system_interface/` may not build a Moteus frame; it sequences the others.
- Every layer reports failures as a structured line, not a sentence. A reader
  greps `ERR`/`WARN` and a key, not prose.

## `arm6_ctrl` - operator-facing controller nodes

```
trajectory/   joint_controller, pose_controller          (given a target, go)
teleop/       joy_stick_controller, joy_stick_controller2 (stick -> target)
tcp/          tool_center_point_controller               (hold a point fixed)
circle/       circle_controller (+ circle_controller3)    (run a demo path)
```

Each node is a separate executable, so the boundary is also a process boundary;
they share no state and only agree on the planning group name and the
`/joint_states` contract.

Two nodes that had grown past a thousand lines are now split inside their own
directory, on the same principle as `arm6_hw`: one unit per question, and the
geometry or the settings in a header the unit can be read against.

```
tcp/
  tcp_kinematics.cpp              tool position, DLS position solve, sine waypoints
  tool_center_point_controller.cpp the node: parameters, MoveIt, the demo phases
teleop/
  joy_servo_math.cpp              deadzone, workspace clamp, DLS: pure functions
  joy_servo_output.cpp            the six senders (velocity, hold, trajectory, gripper)
  joy_servo_run.cpp               the control loop
  joy_stick_controller2.cpp       construction and main()
```

Headers under `include/arm6_ctrl/`: `tcp_kinematics.hpp`, `joy_servo.hpp`,
`joy_stick_controller2.hpp`. No other package consumes them - `arm6_ctrl` is
the only consumer of its own headers, which is why they are private to the
target rather than exported.

**Note on `circle/circle_controller3.cpp`:** the file is present in `circle/`
(311 lines) with no `add_executable` entry in `CMakeLists.txt`, so it is not
compiled or installed. Whether it becomes a supported variant or is dropped is
deferred until the circle demos are consolidated.

## `arm6_can`, `arm6_dyn`, `arm6_msgs`, `arm6_desc`, `arm6_moveit`

These stay single-purpose and flat on purpose:

| package | shape | why no sub-layering |
|---|---|---|
| `arm6_can` | one node module + one client module + launch | the node is the interface; splitting it would split one service handler |
| `arm6_dyn` | one node module + a config yaml + a URDF copy | the gravity model and the node are the same object |
| `arm6_msgs` | three `.srv` | nothing to layer |
| `arm6_desc` | xacro + meshes + launch | geometry only |
| `arm6_moveit` | config + launch | generated-then-edited MoveIt configuration |

## Cross-package contracts

Only three things cross a package boundary, and each is deliberate:

1. `ros2_control` `<plugin>` string: `arm6_hw/<ClassName>` in
   `arm6_moveit/config/*.real.ros2_control.xacro`.
2. The planning group name `arm6` and the joint names `Joint1..Joint6`: shared
   by `arm6_moveit/config/*.srdf`, `kinematics.yaml`, `ros2_controllers.yaml`
   and every node in `arm6_ctrl`. Joint names are **not** renamed anywhere -
   the URDF, the SRDF, the controller config and the hardware parameters all
   agree on them, and a mismatch fails silently at runtime.
3. The gripper command topic and the `Joint7` name: `arm6_hw` parameter defaults
   must match whatever publishes them.
