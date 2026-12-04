# arm6-stack

[![CI](https://github.com/zijueyi1/arm6-stack/actions/workflows/ci.yml/badge.svg)](https://github.com/zijueyi1/arm6-stack/actions/workflows/ci.yml)

Two generations of host-side control stack for a 6-axis arm plus gripper,
driven twice: a USB2CAN bridge (gen-1, 11-bit custom frame ids and hand-written
bit-field addressing) and a ROS 2 `ros2_control` stack (gen-2, 29-bit multiplex
addressing on CAN-FD). The interesting architectural contrast is where the gear
ratio is applied, how a joint is addressed, and where calibration lives. The
`mjbots::moteus` driver is a third-party library (Apache-2.0) consumed through
its published API; the Moteus wire protocol is not reimplemented here.

## Architecture highlights

- **Synchronous CAN-FD transport (`arm6_hw`)**: `CanFdTransport` implements
  `mjbots::moteus::Transport` directly over raw Linux SocketCAN (`BlockingCycle`
  with bounded `ppoll` and rate-limited `CAN_ERR_FLAG` accounting), avoiding the
  library's background event-loop thread on the `ros2_control` update thread.
- **Ordered fault and staleness timeline**: `read_timeout_ms` (50 ms),
  `stale_after_s` (200 ms), `max_lost_polls` (5 = 250 ms), and the Moteus
  `guard_timeout_s` watchdog (100 ms) sit on a single ordered timeline so joints
  go safe before poll loss escalates (`docs/design-qa.md` Q3).
- **Single-library layering inside `arm6_hw`**: `lifecycle/`, `startup/`,
  `feedback/`, `command/`, `gripper/`, `transport/`, and `param_util` separate
  responsibilities inside one `pluginlib` shared library, with `transport/`
  kept free of ROS headers (`tools/check_transport.sh`).
- **Controller nodes (`arm6_ctrl`) & Pinocchio dynamics (`arm6_dyn`)**:
  trajectory demos, damped-least-squares Cartesian joystick servo, fixed-TCP
  demo, closed-loop circle trajectory, and an optional standalone Pinocchio
  gravity/inverse-dynamics node.

## What is in the box

```text
stack/              ROS 2 workspace; each subdirectory is one ament package
stack/arm6_msgs/    .srv definitions for the USB2CAN bridge
stack/arm6_hw/      ros2_control SystemInterface for Moteus joints over CAN-FD
stack/arm6_can/     gen-2 CAN node (service-facing, python)
stack/arm6_ctrl/    joystick / pose / tcp / circle controller nodes
stack/arm6_dyn/     Pinocchio gravity-compensation node
stack/arm6_desc/    URDF, xacro and meshes
stack/arm6_moveit/  MoveIt 2 configuration
third_party/        vendored third-party headers (moteus only; Apache-2.0)
docs/               build notes, baseline build, layering, size accounting, design Q&A
tests/host/         host behavioral test suite (Python unittest + standalone C++ tests)
tools/              container recipe and standalone transport compile check
```

Gen-1 host tools (`bridge/`) and simulation (`sim/`) are not included in this
ROS 2 stack.

Documentation, in the order a reader needs it:

- `docs/BUILD-NOTES.md` — container setup, the Colima `/Volumes` mount trap,
  dependency fixes, and per-package measured build output
- `docs/build-baseline.md` — pre-vendoring baseline failure and package table
- `docs/layers.md` — internal layering inside `arm6_hw`, `arm6_ctrl`, and
  cross-package contracts
- `docs/flash-budget.md` — `install/` + `build/` disk footprint and per-unit
  line counts against the 700-line ceiling
- `docs/design-qa.md` — eight technical trade-off questions and open hardware
  measurements

## Build and verify

There is no native ROS 2 on macOS, so C++ builds run inside a Linux container.
Two things bite on macOS + Colima and both are handled below.

**1. `<external-volume>/...` is not visible inside the container.** Colima mounts `$HOME`
by default; a bind mount of a path under `/Volumes` silently appears as an empty
directory. Copy the checkout under `$HOME` first:

```sh
rsync -a --delete ./ "$HOME/ros_ws_arm6/"
docker run --rm -v "$HOME/ros_ws_arm6:/ws" -w /ws arm6-build:humble \
  bash -lc 'source /opt/ros/humble/setup.bash && colcon build --base-paths stack'
```

Build with `--base-paths stack` because the packages are not under `src/`. The
resulting `build/`, `install/`, and `log/` trees land in the workspace copy
under `$HOME`, never in the checkout.

**2. The base image lacks the build dependencies.** `ros:humble-ros-base` has no
`hardware_interface`, no MoveIt, and no colcon extensions. `tools/make_image.sh`
builds `arm6-build:humble` once; afterwards builds are offline. The package list
is in `docs/BUILD-NOTES.md` §3.

Single translation unit compile check (no ROS headers needed, catches breaks in
the CAN-FD transport adapter on its own):

```sh
bash tools/check_transport.sh
```

Python nodes can be syntax-checked on the host:

```sh
python3 -m py_compile $(find stack -name '*.py' | sort)
```

Host behavioral tests (zero external pip or ROS 2 packages needed; exercises the
real Python nodes and C++ units with lightweight SocketCAN, ROS 2, and MoveIt
stubs under `tests/host/stubs/`):

```sh
sh tests/host/run.sh
```

`tests/host/run.sh` runs five behavioral stages and cleans up temporary compiled
binaries on exit:

1. `arm6_can` (`usb2can_node.py`, `home_position_client.py`) and `arm6_dyn`
   (`gravity_controller_node.py`) — 10 `unittest` cases covering CLI
   `--config-kp-base`/`--config-kd-base` and `--ros-args` unpacking, cycle CSV
   logging, gain scaling, and startup abort safety when transport initialization,
   joint feedback, or initial polling fails (verifying `enable_all()` is never
   called);
2. `arm6_hw` `CanFdTransport` (`canfd_transport.cpp`) — `CAN_ERR_FLAG` error
   counting without throwing and `check_replies()` deadline guards across
   timeouts, error bursts, and `POLLERR`;
3. `arm6_hw` `MoteusJointSystem` (`lifecycle.cpp` + `startup`/`command`/
   `feedback`/`gripper`/`param_util`) — `on_activate()` keeping `active_` false
   when `send_hold_current_commands()` fails and `on_configure()` error paths
   invoking `cleanup_resources()`;
4. `arm6_ctrl` `tcp_kinematics.cpp` — `makeSinSwing()` zero/negative cycle and
   sample rejection, `getTcpPos()` link vs. offset fallback, and
   `solvePositionIK()` convergence/bounds;
5. `arm6_ctrl` `tool_center_point_controller.cpp` — CLI parameter bounds checks
   (`num_waypoints <= 0`, non-positive or non-finite amplitudes).

These behavioral tests are distinct from the ROS 2 package `ament_*` scaffold
linters (`arm6_can/test/`, `arm6_desc/test/`, and `ament_lint_auto` hooks in
`arm6_ctrl`/`arm6_hw`/`arm6_msgs`), which check copyright headers (skipped in
`arm6_can/test/test_copyright.py`), flake8 style, and pep257 docstrings only
and do not run node or hardware-plugin logic.

## Measured numbers

Clean `colcon build` on `arm6-build:humble` (aarch64):

| metric | measured | budget / limit |
|---|---|---|
| Packages built | 7 / 7 (`26.1s`) | 7 / 7 |
| `install/` disk size | 28 MB | — |
| `build/` disk size | 82 MB | — |
| Total `install/` + `build/` | 110 MB | < 200 MB |
| Largest C++ unit (`joy_stick_controller.cpp`) | 650 lines | <= 700 lines |
| `stack/` C++ source | 24 files, 5 092 lines | — |
| `stack/` Python source | 32 files, 3 445 lines | — |
| `third_party/moteus/` headers | 6 files, 4 641 lines | Apache-2.0 |
| `tests/host/` suite + stubs | 32 files, 3 243 lines | 5 host stages PASS |

## Documented limits

- No joint hardware is attached to any build in this repository. Everything
  that talks CAN has been reviewed and compiled, not driven.
- `third_party/moteus/` is the Moteus C++ driver, vendored so the include path
  is reproducible. The Moteus protocol is not reimplemented here; the adapter
  class is.
- `stack/arm6_ctrl/` and `stack/arm6_moveit/` need MoveIt 2 at build time. They
  are compiled in the container image, never on the host.
- `stack/arm6_dyn/` imports `pinocchio` at runtime, which is not bundled in
  `arm6-build:humble` and must be installed in the runtime environment.
- Calibration numbers are load- and assembly-specific and have not been
  re-measured on a physical arm; they are the values the controller shipped with.

## Licence

MIT, `Copyright (c) 2025 xiaowen08` and `Copyright (c) 2026 Evan Yi`. See
`LICENSE` and `NOTICE`; the vendored Moteus headers stay Apache-2.0
(`Copyright 2023 mjbots Robotic Systems, LLC`) with their licence headers
intact.
