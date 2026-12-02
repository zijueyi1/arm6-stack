// SPDX-License-Identifier: MIT
// Lightweight ros2_control SystemInterface base class for host unit tests.

#ifndef TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_SYSTEM_INTERFACE_HPP_
#define TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_SYSTEM_INTERFACE_HPP_

#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace hardware_interface
{

class SystemInterface
{
public:
  virtual ~SystemInterface() = default;

  virtual CallbackReturn on_init(const HardwareInfo & hardware_info)
  {
    info_ = hardware_info;
    return CallbackReturn::SUCCESS;
  }

  virtual CallbackReturn on_configure(const rclcpp_lifecycle::State &)
  {
    return CallbackReturn::SUCCESS;
  }

  virtual CallbackReturn on_activate(const rclcpp_lifecycle::State &)
  {
    return CallbackReturn::SUCCESS;
  }

  virtual CallbackReturn on_deactivate(const rclcpp_lifecycle::State &)
  {
    return CallbackReturn::SUCCESS;
  }

  virtual CallbackReturn on_cleanup(const rclcpp_lifecycle::State &)
  {
    return CallbackReturn::SUCCESS;
  }

  virtual std::vector<StateInterface> export_state_interfaces() = 0;
  virtual std::vector<CommandInterface> export_command_interfaces() = 0;

  virtual return_type read(const rclcpp::Time &, const rclcpp::Duration &) = 0;
  virtual return_type write(const rclcpp::Time &, const rclcpp::Duration &) = 0;

protected:
  HardwareInfo info_;
};

}  // namespace hardware_interface

#endif  // TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_SYSTEM_INTERFACE_HPP_
