# Baseline build

Measured on the initial pre-vendoring tree (before adding `third_party/moteus/`
or splitting the hardware and controller units) - no rename, no split, no
vendored header. This is the number every later pass is compared against.

Method: `docs/BUILD-NOTES.md` §2 (copy under `$HOME`, mount that), image
`arm6-build:humble` (`tools/make_image.sh`).

```sh
rsync -a --delete . "$HOME/ros_ws_arm6/"
docker run --rm -v "$HOME/ros_ws_arm6:/ws" arm6-build:humble bash -lc \
  'cd /ws && source /opt/ros/humble/setup.bash && \
   colcon build --base-paths stack --continue-on-error'
```

## Result with the full dependency image

```text
Starting >>> dummyx2_description
Starting >>> dummyx_hardware
Starting >>> dummyx_interface
Starting >>> dummyx_arm_control
Finished <<< dummyx2_description [0.47s]
Starting >>> dummyx_dynamics
Finished <<< dummyx_dynamics [0.33s]
Failed   <<< dummyx_hardware [0.98s, exited with code 2]
Finished <<< dummyx_interface [5.20s]
Finished <<< dummyx_arm_control [14.7s]
Summary: 4 packages finished [14.8s]
```

`dummyx_usb2can` and `dummyx2_moveit_config` are **not processed** in that run:
both declare `dummyx_hardware` as an execution dependency, so colcon skips them
once it fails. Built on their own, both succeed:

```text
$ colcon build --base-paths stack --packages-select dummyx_usb2can dummyx2_moveit_config
Finished <<< dummyx2_moveit_config [0.35s]
Finished <<< dummyx_usb2can [0.29s]
Summary: 2 packages finished [0.72s]
```

## Per package

| package | type | result | note |
|---|---|---|---|
| `dummyx_interface` | `ament_cmake` + rosidl | **pass** (5.2 s) | generates the three services |
| `dummyx_arm_control` | `ament_cmake` | **pass** (14.7 s) | 6 executables, all MoveIt-linked |
| `dummyx_dynamics` | `ament_python` | **pass** (0.3 s) | nothing is imported at build time, so the missing Pinocchio does not show up here |
| `dummyx_usb2can` | `ament_python` | **pass** (0.3 s) | same: `moteus`/`can` are runtime-only |
| `dummyx2_description` | `ament_python` | **pass** (0.5 s) | installs 7 STL, 2.7 MB |
| `dummyx2_moveit_config` | `ament_cmake` | **pass** (0.35 s) | config-only; `exec_depend`s are not checked at build time |
| `dummyx_hardware` | `ament_cmake` | **FAIL** | see below |

## The one failure, verbatim

```text
/ws/stack/dummyx_hardware/src/dummyx_moteus_hardware.cpp:39:10:
  fatal error: moteus.h: No such file or directory
   39 | #include "moteus.h"
      |          ^~~~~~~~~~
compilation terminated.
gmake[2]: *** [CMakeFiles/dummyx_hardware.dir/build.make:76: ...] Error 1
```

Not a missing dependency and not a missing header: `moteus.h` **is** in the
original tree at `actuator/moteus/lib/cpp/mjbots/moteus/moteus.h`. The
`CMakeLists.txt` include path is both misspelled and one level short:

```cmake
${CMAKE_CURRENT_SOURCE_DIR}/../../../acuator/moteus/lib/cpp/mjbots/moteus
#                       ^^^^^^^ four levels needed, and "actuator" not "acuator"
```

So the package has never compiled from a clean clone of that repository. The
fix is to vendor the headers under `third_party/moteus/` and point
`MOTEUS_INCLUDE_DIR` at them explicitly; the error above is what it is compared
against.

## Also measured: the base image alone

Same tree, base `ros:humble-ros-base` (no `hardware_interface`, no MoveIt):

```text
Summary: 3 packages finished [3.20s]
  2 packages failed: dummyx_arm_control dummyx_hardware
  2 packages not processed
```

`dummyx_arm_control` fails there on `control_msgsConfig.cmake`, `dummyx_hardware`
on `hardware_interfaceConfig.cmake`. Both are dependency gaps in the base image,
not defects in the tree - which is why the baseline above uses the derived image.

## Size of the baseline build products

| tree | size |
|---|---|
| `install/` | 22 MB |
| `build/` | 64 MB |
| `install/dummyx_arm_control` | 17 MB (6 MoveIt-linked executables) |
| `build/dummyx_arm_control` | 58 MB |
| `install/dummyx2_description` | 2.7 MB (meshes) |
| `install/dummyx_interface` | 1.5 MB (generated interfaces) |
| `install/dummyx_hardware` | 24 KB (a failed configure leaves the package dir) |

The 200 MB budget in `docs/flash-budget.md` is met by a factor of two; the
binding constraint there is the translation-unit ceiling, not the byte count.
