// SPDX-License-Identifier: MIT
// Lightweight rclcpp_lifecycle::State stub for host unit tests.

#ifndef TESTS_HOST_STUBS_ROS2_RCLCPP_LIFECYCLE_STATE_HPP_
#define TESTS_HOST_STUBS_ROS2_RCLCPP_LIFECYCLE_STATE_HPP_

#include <cstdint>
#include <string>

namespace rclcpp_lifecycle
{

class State
{
public:
  State() = default;
  State(std::uint8_t id, const std::string & label)
  : id_(id), label_(label)
  {}

  std::uint8_t id() const { return id_; }
  const std::string & label() const { return label_; }

private:
  std::uint8_t id_{0};
  std::string label_{"unconfigured"};
};

}  // namespace rclcpp_lifecycle

#endif  // TESTS_HOST_STUBS_ROS2_RCLCPP_LIFECYCLE_STATE_HPP_
