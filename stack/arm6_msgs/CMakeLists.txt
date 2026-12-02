# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.8)
project(arm6_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Force rosidl Python generation to use the Humble-compatible system Python.
# This workspace may be opened inside a conda shell, but ros2 run and the
# generated interface extensions must stay on Python 3.10.
set(PYTHON_EXECUTABLE /usr/bin/python3 CACHE FILEPATH "Python executable used for rosidl generation" FORCE)
set(Python3_EXECUTABLE /usr/bin/python3 CACHE FILEPATH "Python3 executable used for rosidl generation" FORCE)

# Generate service interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/InitUsb2Can.srv"
  "srv/WriteUsb2Can.srv"
  "srv/ReadUsb2Can.srv"
  DEPENDENCIES std_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
