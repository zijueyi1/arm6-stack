#!/usr/bin/env bash
# Build the container image this repository needs.
#
# The base ROS 2 image is deliberately not enough - see docs/BUILD-NOTES.md §3
# for what is missing and why each package is listed.
set -euo pipefail

IMAGE="${IMAGE:-arm6-build:humble}"
BASE="${BASE:-ros:humble-ros-base}"

cd "$(dirname "$0")/.."
cat > .build_log.Dockerfile <<EOF
FROM ${BASE}
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \\
      build-essential \\
      python3-colcon-common-extensions \\
      python3-pytest \\
      python3-can \\
      ros-humble-hardware-interface \\
      ros-humble-controller-manager \\
      ros-humble-controller-interface \\
      ros-humble-moveit-msgs \\
      ros-humble-moveit-core \\
      ros-humble-moveit-ros-planning-interface \\
      ros-humble-moveit-ros-planning \\
      ros-humble-moveit-ros-move-group \\
      ros-humble-moveit-configs-utils \\
      ros-humble-moveit-simple-controller-manager \\
      ros-humble-control-msgs \\
      ros-humble-trajectory-msgs \\
      ros-humble-std-msgs \\
      ros-humble-tf2 \\
      ros-humble-tf2-geometry-msgs \\
      ros-humble-joy \\
      ros-humble-xacro \\
      ros-humble-joint-state-publisher \\
      ros-humble-robot-state-publisher \\
      libeigen3-dev \\
    && rm -rf /var/lib/apt/lists/*
EOF

docker build -t "$IMAGE" -f .build_log.Dockerfile .
rm -f .build_log.Dockerfile
echo "image: $IMAGE"
