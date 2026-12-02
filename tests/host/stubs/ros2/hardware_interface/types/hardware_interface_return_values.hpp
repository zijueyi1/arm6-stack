// SPDX-License-Identifier: MIT
// Lightweight ros2_control return value enums for host unit tests.

#ifndef TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_RETURN_VALUES_HPP_
#define TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_RETURN_VALUES_HPP_

#include <cstdint>

namespace hardware_interface
{

enum class return_type : std::uint8_t
{
  OK = 0,
  ERROR = 1
};

enum class CallbackReturn : std::uint8_t
{
  SUCCESS = 0,
  FAILURE = 1,
  ERROR = 2
};

}  // namespace hardware_interface

#endif  // TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_RETURN_VALUES_HPP_
