// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// Small conversions between the string-typed parameter map that ros2_control
// hands to a hardware plugin and the typed values the plugin actually wants.
// Nothing here touches CAN or the Moteus driver; it is pure plumbing, so it is
// kept in its own translation unit and can be read top to bottom.

#ifndef ARM6_HW__PARAM_UTIL_HPP_
#define ARM6_HW__PARAM_UTIL_HPP_

#include <string>
#include <unordered_map>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"

namespace arm6_hw
{

/// Joint positions travel in turns on the wire and in radians here.
constexpr double kTwoPi = 6.28318530717958647692;

bool has_interface(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces,
  const std::string & name);

std::string get_param(
  const std::unordered_map<std::string, std::string> & params,
  const std::string & name,
  const std::string & fallback);

double to_double(const std::string & value, double fallback);

int to_int(const std::string & value, int fallback);

bool to_bool(const std::string & value, bool fallback);

double initial_position_from_joint(const hardware_interface::ComponentInfo & joint);

}  // namespace arm6_hw

#endif  // ARM6_HW__PARAM_UTIL_HPP_
