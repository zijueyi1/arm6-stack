# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.8)
project(arm6_ctrl)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# Avoid leaking an active Conda environment into executable RUNPATH. ROS Humble
# needs the system libstdc++ that provides GLIBCXX_3.4.30.
get_filename_component(_ros_prefix "${rclcpp_DIR}/../../.." REALPATH)
set(_arm6_ctrl_rpath
  "${_ros_prefix}/lib"
  "${_ros_prefix}/lib/x86_64-linux-gnu"
)

add_executable(joint_controller src/trajectory/joint_controller.cpp)
ament_target_dependencies(
  joint_controller
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
)

add_executable(pose_controller src/trajectory/pose_controller.cpp)
ament_target_dependencies(
  pose_controller
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  tf2
  tf2_geometry_msgs
)

add_executable(circle_controller src/circle/circle_controller.cpp)
ament_target_dependencies(
  circle_controller
  ament_index_cpp
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  tf2
  tf2_geometry_msgs
)

# TCP demo node: keep the TCP fixed in space while J1/J2 swing periodically
add_executable(tool_center_point_controller
  src/tcp/tool_center_point_controller.cpp
  src/tcp/tcp_kinematics.cpp
)
target_include_directories(tool_center_point_controller PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)

ament_target_dependencies(
  tool_center_point_controller
  moveit_core
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  tf2
  tf2_geometry_msgs
)

# Xbox controller node: real-time Cartesian end-effector teleoperation via /joy
add_executable(joy_stick_controller src/teleop/joy_stick_controller.cpp)
ament_target_dependencies(
  joy_stick_controller
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  sensor_msgs
  std_msgs
  trajectory_msgs
  tf2
  tf2_geometry_msgs
)

add_executable(joy_stick_controller2
  src/teleop/joy_stick_controller2.cpp
  src/teleop/joy_servo_math.cpp
  src/teleop/joy_servo_output.cpp
  src/teleop/joy_servo_run.cpp
)
target_include_directories(joy_stick_controller2 PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(
  joy_stick_controller2
  control_msgs
  moveit_core
  rclcpp
  rclcpp_action
  moveit_ros_planning_interface
  moveit_msgs
  sensor_msgs
  std_msgs
  trajectory_msgs
  tf2
  tf2_geometry_msgs
)

set(_arm6_ctrl_targets
  joint_controller
  pose_controller
  circle_controller
  tool_center_point_controller
  joy_stick_controller
  joy_stick_controller2
)
foreach(_target IN LISTS _arm6_ctrl_targets)
  set_target_properties(${_target} PROPERTIES
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "${_arm6_ctrl_rpath}"
    INSTALL_RPATH_USE_LINK_PATH FALSE
  )
endforeach()

install(TARGETS
  joint_controller
  pose_controller
  circle_controller
  tool_center_point_controller
  joy_stick_controller
  joy_stick_controller2
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python plotting script into share/ so ros2 pkg prefix resolves it
install(DIRECTORY scripts/
  DESTINATION share/${PROJECT_NAME}/scripts
  FILES_MATCHING PATTERN "*.py"
  PERMISSIONS OWNER_EXECUTE OWNER_WRITE OWNER_READ
              GROUP_EXECUTE GROUP_READ
              WORLD_EXECUTE WORLD_READ
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.launch.py"
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
