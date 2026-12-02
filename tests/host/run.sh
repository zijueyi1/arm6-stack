#!/usr/bin/env sh
# Host behavioral test runner (macOS/Linux, zero pip or ROS 2 packages needed).
set -eu

REPO_ROOT="$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)"
cd "$REPO_ROOT"

TMP_BIN_DIR="$(mktemp -d)"
cleanup() {
  rm -rf "$TMP_BIN_DIR"
}
trap cleanup EXIT INT TERM

CXX="${CXX:-g++}"
CXXFLAGS="-std=c++17 -O2 -Wall -Wextra -Werror"

echo "==> [1/5] Python behavioral unit tests (arm6_can + arm6_dyn)"
python3 -B tests/host/test_python_nodes.py

echo "==> [2/5] CanFdTransport behavioral tests (canfd_transport.cpp)"
"$CXX" $CXXFLAGS \
  -I stack/arm6_hw/include \
  -I third_party/moteus/include/mjbots/moteus \
  -I tests/host/stubs/socketcan \
  tests/host/test_canfd_transport.cpp \
  tests/host/stubs/socketcan/mock_socketcan.cpp \
  stack/arm6_hw/src/transport/canfd_transport.cpp \
  -ldl \
  -o "$TMP_BIN_DIR/test_canfd_transport"
"$TMP_BIN_DIR/test_canfd_transport"

echo "==> [3/5] arm6_hw lifecycle/startup/command/feedback tests"
"$CXX" $CXXFLAGS \
  -I stack/arm6_hw/include \
  -I third_party/moteus/include/mjbots/moteus \
  -I tests/host/stubs/socketcan \
  -I tests/host/stubs/ros2 \
  tests/host/test_arm6_hw.cpp \
  tests/host/stubs/socketcan/mock_socketcan.cpp \
  stack/arm6_hw/src/transport/canfd_transport.cpp \
  stack/arm6_hw/src/param_util.cpp \
  stack/arm6_hw/src/lifecycle/lifecycle.cpp \
  stack/arm6_hw/src/startup/startup.cpp \
  stack/arm6_hw/src/feedback/feedback.cpp \
  stack/arm6_hw/src/command/command.cpp \
  stack/arm6_hw/src/gripper/gripper.cpp \
  -ldl -lpthread \
  -o "$TMP_BIN_DIR/test_arm6_hw"
"$TMP_BIN_DIR/test_arm6_hw"

echo "==> [4/5] tcp_kinematics behavioral tests (tcp_kinematics.cpp)"
"$CXX" $CXXFLAGS \
  -I stack/arm6_ctrl/include \
  -I tests/host/stubs/moveit \
  -I tests/host/stubs/ros2 \
  tests/host/test_tcp_kinematics.cpp \
  stack/arm6_ctrl/src/tcp/tcp_kinematics.cpp \
  -o "$TMP_BIN_DIR/test_tcp_kinematics"
"$TMP_BIN_DIR/test_tcp_kinematics"

echo "==> [5/5] tool_center_point_controller parameter bounds checks"
"$CXX" -std=c++17 -O2 -Wall -Wextra -Werror -Wno-sign-compare \
  -I stack/arm6_ctrl/include \
  -I tests/host/stubs/moveit \
  -I tests/host/stubs/ros2 \
  stack/arm6_ctrl/src/tcp/tool_center_point_controller.cpp \
  stack/arm6_ctrl/src/tcp/tcp_kinematics.cpp \
  -o "$TMP_BIN_DIR/test_tcp_ctrl"

for bad_args in \
  "-p num_waypoints:=0" \
  "-p num_waypoints:=-5" \
  "-p swing_amplitude:=0.0" \
  "-p swing_amplitude:=nan" \
  "-p swing_amplitude:=inf" \
  "-p j1_amplitude:=-0.1" \
  "-p j1_amplitude:=nan"
do
  # shellcheck disable=SC2086
  if "$TMP_BIN_DIR/test_tcp_ctrl" --ros-args $bad_args; then
    echo "FAIL: expected non-zero exit for: $bad_args" >&2
    exit 1
  fi
done

"$TMP_BIN_DIR/test_tcp_ctrl" --ros-args -p num_waypoints:=8 -p swing_amplitude:=0.2 -p j1_amplitude:=0.1
echo "test_tcp_ctrl: OK"
echo "ALL HOST TESTS PASSED"
