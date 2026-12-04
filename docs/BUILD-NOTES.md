# Build notes

Everything here was measured on the development machine (Apple silicon, macOS,
Colima + Docker, `ros:humble-ros-base`, aarch64 image). Numbers are from actual
runs, not estimates; where a run is not reproducible on the host it says so.

## 1. Why the build runs in a container

ROS 2 Humble has no official macOS build. `colcon`, `ament_cmake`, `rosidl` and
the `ros2_control` headers only exist in the container. Python syntax checks
and the stub-backed unit tests in `tests/host/run.sh` run on the host; the full
ROS 2 package build cannot.

## 2. The `/Volumes` mount trap

Colima mounts `$HOME` into the VM by default. Any bind mount of a path outside
`$HOME` — such as a checkout under `<external-volume>/...` — is created and then appears
**empty** inside the container. It is not an error: `docker run` exits 0, the
directory exists, it just has no files.

Measured:

```sh
$ docker run --rm -v "<external-volume>/.../arm6-stack/stack:/ws/src:ro" \
    ros:humble-ros-base ls /ws/src
                                    # <- no output, no error
$ docker run --rm -v "$HOME/ros_mount_probe:/ws:ro" ros:humble-ros-base ls /ws
f.txt
```

Consequence: a `colcon build` against a `/Volumes` mount builds *nothing* and
reports success. The symptom is `Summary: 0 packages finished`, which is easy to
mistake for an empty workspace.

Rule used throughout this repository:

```sh
rsync -a --delete ./ "$HOME/ros_ws_arm6/"          # checkout -> $HOME
docker run --rm -v "$HOME/ros_ws_arm6:/ws" arm6-build:humble \
  bash -lc 'cd /ws && source /opt/ros/humble/setup.bash && \
            colcon build --base-paths stack --continue-on-error'
```

`build/ install/ log/` therefore always land in `$HOME/ros_ws_arm6/`, never in
the checkout, which is also why `.gitignore` lists them anyway (a stray
`colcon build` from the checkout root is a common mistake).

## 3. The image

`ros:humble-ros-base` (1.11 GB, aarch64) is not enough: it ships
`rclcpp`, `rclcpp_lifecycle`, `pluginlib`, `sensor_msgs` and 184 `ros-humble-*`
packages, but **not** `hardware_interface`, **not** MoveIt, and no colcon
extensions.

`tools/make_image.sh` builds `arm6-build:humble` on top of it. What it adds and
why:

| Package | Needed by | Why it is not in the base image |
|---|---|---|
| `hardware_interface`, `controller_manager`, `controller_interface` | `stack/arm6_hw`, `stack/arm6_moveit` | part of `ros2_control`, split out of `ros_base` |
| `moveit_core`, `moveit_ros_planning_interface`, `moveit_ros_planning`, `moveit_ros_move_group`, `moveit_msgs`, `moveit_configs_utils`, `moveit_simple_controller_manager` | `stack/arm6_ctrl`, `stack/arm6_moveit` | MoveIt 2 is a separate distribution slice |
| `control_msgs`, `trajectory_msgs`, `tf2`, `tf2_geometry_msgs`, `joy` | `stack/arm6_ctrl`, `stack/arm6_can` | not pulled in by `ros_base` |
| `xacro`, `robot_state_publisher`, `joint_state_publisher` | `stack/arm6_desc`, `stack/arm6_moveit` | runtime only, but needed to expand the URDF when checking it |
| `python3-colcon-common-extensions` | everything | the base image has no colcon |
| `python3-pytest`, `python3-can` | `stack/arm6_can` tests, CAN tools | not in the base image |
| `libeigen3-dev` | `stack/arm6_ctrl` | MoveIt headers include Eigen |

First build of the image pulls ~52 MB of apt indices and a few hundred MB of
packages; it is a one-off. Afterwards builds are fully offline, so
`--network=none` works.

## 4. Baseline build before vendoring

The pre-vendoring baseline build is recorded in `docs/build-baseline.md`: which
packages compile as-is, which do not, and the exact error for each. That file
is the honest starting point for every build comparison.

The one structural defect in the initial package definitions is worth calling out
here: `dummyx_hardware/CMakeLists.txt` pointed its include path at
`../../../acuator/moteus/lib/cpp/mjbots/moteus`, which is (a) misspelled
(`acuator`) and (b) one directory level short, so the Moteus header was never
found. The vendored `third_party/moteus/` in this repository replaces that path.

## 5. What cannot be verified here

- Anything that needs a CAN interface and a physical joint: `arm6_hw` startup,
  feedback assembly, the stall-seek homing sequence.
- `arm6_dyn` needs Pinocchio and the runtime gravity model; the node imports
  `pinocchio`, which is not part of any ROS apt slice here.
- MoveIt planning runs need a display/RViz and a motion plan; only the build is
  checked.

## 6. Closing out the two baseline failures

`docs/build-baseline.md` records two failing packages under the base image, one
under the dependency image. Each failure has a concrete resolution below.

### 6.1 `dummyx_hardware` / `arm6_hw` - RESOLVED

Baseline symptom, verbatim from `docs/build-baseline.md`:

```text
/ws/stack/dummyx_hardware/src/dummyx_moteus_hardware.cpp:39:10:
  fatal error: moteus.h: No such file or directory
```

Not a missing dependency: the include path pointed at a directory that does not
exist (`acuator`, and one level short). Fixed by vendoring the six headers under
`third_party/moteus/include/` and declaring the path as a cache variable,
`MOTEUS_INCLUDE_DIR`.

Measured both ways, so the statement has two halves:

| condition | result |
|---|---|
| vendored headers + `MOTEUS_INCLUDE_DIR` | `Finished <<< arm6_hw [16.6s]` |
| no vendoring, old relative path | `fatal error: moteus.h: No such file or directory` |

The correct wording for this package is therefore **"builds with the vendored
header, does not build without it"**, not "builds". `tools/check_transport.sh`
narrows it further: the transport unit compiles standalone against those
headers, which proves the adapter compiles without ROS; `sh tests/host/run.sh`
then exercises `CanFdTransport` and `MoteusJointSystem` lifecycle behavior on
the host using SocketCAN and ROS 2 stubs.

### 6.2 `dummyx_arm_control` / `arm6_ctrl` - RESOLVED, no source change for `control_msgs`

Baseline symptom:

```text
CMake Error at CMakeLists.txt:13 (find_package):
  Could not find a package configuration file provided by "control_msgs"
```

Re-measured against `ros:humble-ros-base` on the current tree: identical error.
The package was never defective — the base image ships 184 `ros-humble-*`
packages and `control_msgs` is not one of them. `tools/make_image.sh` installs
`ros-humble-control-msgs`, `ros-humble-trajectory-msgs`, `ros-humble-moveit-*`
and `libeigen3-dev`; with `arm6-build:humble` the package compiles:

```text
Finished <<< arm6_ctrl [25.9s]
```

If someone builds on a different machine and sees `control_msgsConfig.cmake`
again, the fix is the image, not the tree:

```sh
apt-get install -y ros-humble-control-msgs ros-humble-trajectory-msgs
```

One source change did become necessary in `arm6_ctrl`: splitting the TCP node
moved `moveit/robot_state/robot_state.h` into a header that the target includes
directly, and the package had been getting MoveIt headers only transitively
through `moveit_ros_planning_interface`. `moveit_core` is now declared in both
`CMakeLists.txt` and `package.xml`.

All seven packages finish cleanly in `arm6-build:humble`:

```text
Finished <<< arm6_desc      [0.50s]
Finished <<< arm6_dyn       [0.36s]
Finished <<< arm6_msgs      [8.95s]
Finished <<< arm6_hw        [16.6s]
Finished <<< arm6_moveit    [1.35s]
Finished <<< arm6_can       [0.71s]
Finished <<< arm6_ctrl      [25.9s]
Summary: 7 packages finished [26.1s]
```

### 6.3 Two things that briefly looked like failures and were not

- **`catkin_pkg` enforces a valid RFC-style maintainer email** across all
  `package.xml` manifests (invalid/placeholder strings fail all four Python
  and CMake packages at once), so every manifest carries a valid email address.
- **`struct CanFdTransport::Options has no member named rx_extra_wait_ns`**.
  The adapter field and `mjbots`'s `Fdcanusb::Options` field are spelled
  differently on purpose: `poll_grace_ns` here, `rx_extra_wait_ns` in the
  `mjbots` API.

## 7. Unfinished items

The following items are deliberately left open:

1. **`stack/arm6_ctrl/src/circle/circle_controller3.cpp` (311 lines) is not
   built.** No `add_executable` line references it in `CMakeLists.txt`, and it
   is installed nowhere. Recorded in `docs/layers.md`; whether to keep or drop
   it is deferred until the circle demos are consolidated.
2. **`stop_decel_time_` and `stop_final_vel_` in the joystick servo node are
   declared and never used.** Carried over unchanged during the servo refactor
   rather than quietly deleted.
3. **`joy_stick_controller.cpp` (650 lines) is not split.** It is the gen-1
   version of the same node and still one unit; the split of
   `joy_stick_controller2.cpp` is the template if it is ever wanted.
4. **ROS 2 scaffold linters vs. host behavioral tests.** Standard lint hooks sit
   under `BUILD_TESTING` in `arm6_ctrl`, `arm6_hw`, and `arm6_msgs`, and
   boilerplate lint tests sit in `arm6_can/test/` (`test_copyright.py` is
   skipped; `test_flake8.py`/`test_pep257.py` check style only) and
   `arm6_desc/test/`. Those package linters do not exercise runtime behavior.
   Permanent host behavioral tests live in `tests/host/run.sh` (10 Python
   `unittest` cases + 4 standalone C++ binaries compiled with
   `-Wall -Wextra -Werror` against lightweight stubs in `tests/host/stubs/`).
   Hardware-in-the-loop CAN bus tests are still open (§5).

## 8. Measured sizes of the current build

`install/` 28 MB, `build/` 82 MB — 110 MB total against a 200 MB budget.

| package | `install/` | `build/` |
|---|---|---|
| `arm6_ctrl` | 17 MB | 60 MB |
| `arm6_hw` | 6.5 MB | 17 MB |
| `arm6_desc` | 2.7 MB | 56 KB |
| `arm6_msgs` | 1.5 MB | 4.0 MB |
| `arm6_moveit` | 232 KB | 448 KB |
| `arm6_can` | 192 KB | 96 KB |
| `arm6_dyn` | 168 KB | 92 KB |

Largest translation unit after the splits: `joy_stick_controller.cpp` at 650
lines — under the 700-line ceiling, and the only non-third-party C++ file between
500 and 700 lines (`joy_servo_run.cpp` is 536). Before splitting, the two
largest units were 1245 (`moteus_system.cpp`) and 1106
(`joy_stick_controller2.cpp`).
