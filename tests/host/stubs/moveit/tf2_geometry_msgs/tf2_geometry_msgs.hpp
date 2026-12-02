// SPDX-License-Identifier: MIT
// Lightweight tf2_geometry_msgs stub for host tests.

#ifndef TESTS_HOST_STUBS_MOVEIT_TF2_GEOMETRY_MSGS_HPP_
#define TESTS_HOST_STUBS_MOVEIT_TF2_GEOMETRY_MSGS_HPP_

#include "tf2/LinearMath/Quaternion.h"

namespace tf2
{

inline geometry_msgs::msg::Quaternion toMsg(const Quaternion &)
{
  return geometry_msgs::msg::Quaternion{};
}

}  // namespace tf2

#endif  // TESTS_HOST_STUBS_MOVEIT_TF2_GEOMETRY_MSGS_HPP_
