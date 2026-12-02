// SPDX-License-Identifier: MIT
// Lightweight ros2_control HardwareInfo structs for host unit tests.

#ifndef TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_HARDWARE_INFO_HPP_
#define TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_HARDWARE_INFO_HPP_

#include <string>
#include <unordered_map>
#include <vector>

namespace hardware_interface
{

struct InterfaceInfo
{
  std::string name;
  std::string initial_value;
  std::unordered_map<std::string, std::string> parameters;
};

struct ComponentInfo
{
  std::string name;
  std::string type;
  std::unordered_map<std::string, std::string> parameters;
  std::vector<InterfaceInfo> command_interfaces;
  std::vector<InterfaceInfo> state_interfaces;
};

struct HardwareInfo
{
  std::string name;
  std::string type;
  std::unordered_map<std::string, std::string> hardware_parameters;
  std::vector<ComponentInfo> joints;
};

}  // namespace hardware_interface

#endif  // TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_HARDWARE_INFO_HPP_
