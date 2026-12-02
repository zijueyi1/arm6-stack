#!/usr/bin/env bash
# Compile the CAN-FD transport unit on its own, without ROS.
#
# This is the one C++ unit in the tree that has no ROS dependency: it needs the
# vendored Moteus headers and the Linux CAN headers, nothing else. Compiling it
# standalone is therefore a real check, not a syntax ritual - a breakage in the
# adapter shows up here in two seconds instead of behind a MoveIt build.
#
# Usage: tools/check_transport.sh
# Requires: docker + the image from tools/make_image.sh (see docs/BUILD-NOTES.md).
set -euo pipefail

cd "$(dirname "$0")/.."
IMAGE="${IMAGE:-arm6-build:humble}"
WS="${WS:-$HOME/ros_ws_arm6}"

rsync -a --delete --exclude build --exclude install --exclude log ./ "$WS/"
mkdir -p "$WS/.build_log"

docker run --rm -v "$WS:/ws" "$IMAGE" bash -lc '
set -euo pipefail
cd /ws
g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only \
  -I stack/arm6_hw/include \
  -I third_party/moteus/include/mjbots/moteus \
  stack/arm6_hw/src/transport/canfd_transport.cpp
echo "transport unit: OK"
'
