# Size accounting

There is no MCU and no flash image in this project, so the usual "flash budget"
question does not apply. What does apply is the cost of the build products: how
much disk a colleague needs to build the stack, and how much of it is a single
oversized translation unit.

## Rules

1. Sizes are **measured**, never estimated. The numbers below come from
   `du -sh install build` after a clean `colcon build` in the container; the
   command is repeated in §1 so it can be re-run rather than trusted.
2. Source size is reported per package as tracked lines of the current tree, so
   a split shows up as "same total lines, smaller largest unit".
3. The interesting column for a reviewer is **largest translation unit**, not
   the total: a 1245-line file that owns the CAN transport, the feedback path
   and the lifecycle hooks is a review problem at any total size.
4. No number in this file may be inherited from another project in the same
   family — different toolchain, different flags, different result.

## Budget

Target: a full clean `colcon build` of `stack/` in the container stays under
**200 MB** of `install/` + `build/`, and no C++ translation unit exceeds
**700 lines**. The second half is the real constraint; the first is a sanity
check.

## 1. Bytes

Measured 2026-11-29 on `arm6-build:humble`, aarch64, after
`rm -rf build install log` and a full build of all seven packages:

| tree | size |
|---|---|
| `install/` | **28 MB** |
| `build/` | **82 MB** |
| total | **110 MB** |
| budget | 200 MB |
| headroom | 90 MB |

Per package:

| package | `install/` | `build/` | what dominates |
|---|---|---|---|
| `arm6_ctrl` | 17 MB | 60 MB | six MoveIt-linked executables |
| `arm6_hw` | 6.5 MB | 17 MB | the plugin and its Moteus templates |
| `arm6_desc` | 2.7 MB | 56 KB | 7 STL meshes, 2.7 MB of them |
| `arm6_msgs` | 1.5 MB | 4.0 MB | generated interfaces |
| `arm6_moveit` | 232 KB | 448 KB | config only |
| `arm6_can` | 192 KB | 96 KB | python |
| `arm6_dyn` | 168 KB | 92 KB | python |

`arm6_ctrl` is 61% of `install/` and 73% of `build/`, and it is all link
product: six executables that each pull in MoveIt. Nothing here is removable
without removing an executable, and no executable is unused — all six are
installed and referenced by a launch file.

The baseline build recorded in `docs/build-baseline.md` came in at 22 MB +
64 MB = 86 MB. The full build is 24 MB larger because the baseline counted only
the four packages that finished and skipped the two MoveIt packages that colcon
left unprocessed after the hardware failure. It is not a regression; it is a
different package set.

Reproduce:

```sh
rsync -a --delete --exclude build --exclude install --exclude log \
      --exclude .git ./ "$HOME/ros_ws_arm6/"
docker run --rm -v "$HOME/ros_ws_arm6:/ws" arm6-build:humble bash -lc \
  'cd /ws && rm -rf build install log && source /opt/ros/humble/setup.bash && \
   colcon build --base-paths stack --continue-on-error'
du -sh "$HOME/ros_ws_arm6"/{install,build}
```

## 2. Largest translation unit

Measured against the current tree, third-party files separated out because a
vendored header is not this project's to split.

| file | lines | status |
|---|---|---|
| `arm6_ctrl/src/teleop/joy_stick_controller.cpp` | 650 | single-unit node |
| `arm6_ctrl/src/teleop/joy_servo_run.cpp` | 536 | one function; see note |
| `arm6_ctrl/src/tcp/tool_center_point_controller.cpp` | 483 | was 564 |
| `arm6_hw/src/transport/canfd_transport.cpp` | 371 | was inside a 1245-line unit |
| `arm6_hw/src/lifecycle/lifecycle.cpp` | 351 | was inside a 1245-line unit |
| `arm6_ctrl/src/circle/circle_controller.cpp` | 311 | MoveIt Cartesian demo |
| `arm6_ctrl/src/circle/circle_controller3.cpp` | 311 | present in tree, **not built** |
| `arm6_ctrl/src/teleop/joy_stick_controller2.cpp` | 246 | was 1106 |
| `arm6_hw/src/feedback/feedback.cpp` | 192 | was inside a 1245-line unit |
| `arm6_hw/src/command/command.cpp` | 158 | was inside a 1245-line unit |
| `arm6_hw/src/gripper/gripper.cpp` | 146 | was inside a 1245-line unit |
| `arm6_ctrl/src/teleop/joy_servo_output.cpp` | 130 | was inside 1106 |
| `arm6_ctrl/include/arm6_ctrl/joy_stick_controller2.hpp` | 130 | split header |
| `arm6_ctrl/src/tcp/tcp_kinematics.cpp` | 106 | was inside 564 |
| `arm6_hw/include/arm6_hw/canfd_transport.hpp` | 104 | split header |
| `arm6_ctrl/include/arm6_ctrl/joy_servo.hpp` | 101 | split header |
| `arm6_hw/src/startup/startup.cpp` | 50 | was inside a 1245-line unit |

Largest: 650, against a ceiling of 700.

Previously the two largest units were 1245 lines (`moteus_system.cpp`, now split
into six translation units) and 1106 lines (`joy_stick_controller2.cpp`, now
split into four). Both ceilings are met by real files, not by reclassifying
code as generated.

Third-party, excluded from the ceiling because they are not ours to split:

| file | lines |
|---|---|
| `third_party/moteus/include/mjbots/moteus/moteus_protocol.h` | 1548 |
| `third_party/moteus/include/mjbots/moteus/moteus_transport.h` | 1153 |
| `third_party/moteus/include/mjbots/moteus/moteus.h` | 1151 |
| `third_party/moteus/include/mjbots/moteus/moteus_multiplex.h` | 674 |

Note on `joy_servo_run.cpp` (536): it is a single function, `run()`, and the
loop it contains reads the pad, integrates a Cartesian target, solves and
publishes in one pass over shared state. Cutting it into functions would mean
threading eight locals through signatures or promoting them to members — more
coupling, not less. It stays whole, and the 700-line ceiling is what makes that
acceptable rather than merely convenient.

## 3. Python nodes

Two python nodes are larger than any C++ unit here. Neither was in scope for a
split, and both are single-purpose modules whose structure is a class and its
helpers:

| file | lines |
|---|---|
| `arm6_dyn/arm6_dyn/gravity_controller_node.py` | 792 |
| `arm6_can/arm6_can/usb2can_node.py` | 718 |

## 4. Source total

| | files | lines |
|---|---|---|
| tracked files in the repository | 156 | - |
| `stack/` C++ (`*.cpp`, `*.hpp`) | 24 | 5 092 |
| `stack/` python (`*.py`) | 32 | 3 445 |
| `tests/host/` behavioral tests + stubs | 32 | 3 243 |
| `third_party/moteus/` (headers only, Apache-2.0) | 6 | 4 641 |

The vendored headers are 35% of the C++/Python line count (4 641 / 13 178) and
0% of this project's authorship. Anyone quoting a "lines of code" figure for
this repository should quote the `stack/` number and say so.
