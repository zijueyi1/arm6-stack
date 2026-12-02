// SPDX-License-Identifier: MIT
// Lightweight ros2_control StateInterface/CommandInterface stubs for host tests.

#ifndef TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_HANDLE_HPP_
#define TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_HANDLE_HPP_

#include <string>

namespace hardware_interface
{

class InterfaceHandleBase
{
public:
  InterfaceHandleBase(
    const std::string & prefix_name,
    const std::string & interface_name,
    double * value_ptr)
  : prefix_name_(prefix_name),
    interface_name_(interface_name),
    value_ptr_(value_ptr)
  {}

  const std::string & get_prefix_name() const { return prefix_name_; }
  const std::string & get_interface_name() const { return interface_name_; }
  double get_value() const { return value_ptr_ ? *value_ptr_ : 0.0; }
  void set_value(double v)
  {
    if (value_ptr_) {
      *value_ptr_ = v;
    }
  }

private:
  std::string prefix_name_;
  std::string interface_name_;
  double * value_ptr_{nullptr};
};

class StateInterface : public InterfaceHandleBase
{
public:
  using InterfaceHandleBase::InterfaceHandleBase;
};

class CommandInterface : public InterfaceHandleBase
{
public:
  using InterfaceHandleBase::InterfaceHandleBase;
};

}  // namespace hardware_interface

#endif  // TESTS_HOST_STUBS_ROS2_HARDWARE_INTERFACE_HANDLE_HPP_
