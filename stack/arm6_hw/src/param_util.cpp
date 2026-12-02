// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.

#include "arm6_hw/param_util.hpp"

#include <algorithm>
#include <exception>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace arm6_hw
{

bool has_interface(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces,
  const std::string & name)
{
  return std::any_of(
    interfaces.begin(), interfaces.end(),
    [&](const auto & interface) { return interface.name == name; });
}

std::string get_param(
  const std::unordered_map<std::string, std::string> & params,
  const std::string & name,
  const std::string & fallback)
{
  const auto it = params.find(name);
  return it == params.end() ? fallback : it->second;
}

double to_double(const std::string & value, double fallback)
{
  if (value.empty()) {
    return fallback;
  }
  try {
    return std::stod(value);
  } catch (const std::exception &) {
    return fallback;
  }
}

int to_int(const std::string & value, int fallback)
{
  if (value.empty()) {
    return fallback;
  }
  try {
    return std::stoi(value);
  } catch (const std::exception &) {
    return fallback;
  }
}

bool to_bool(const std::string & value, bool fallback)
{
  if (value.empty()) {
    return fallback;
  }
  if (value == "true" || value == "True" || value == "1") {
    return true;
  }
  if (value == "false" || value == "False" || value == "0") {
    return false;
  }
  return fallback;
}

double initial_position_from_joint(const hardware_interface::ComponentInfo & joint)
{
  for (const auto & interface : joint.state_interfaces) {
    if (interface.name == hardware_interface::HW_IF_POSITION) {
      return to_double(interface.initial_value, 0.0);
    }
  }
  return 0.0;
}

}  // namespace arm6_hw
