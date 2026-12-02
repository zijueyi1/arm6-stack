// SPDX-License-Identifier: MIT
// Lightweight sensor_msgs::msg::JointState stub for host unit tests.

#ifndef TESTS_HOST_STUBS_ROS2_SENSOR_MSGS_MSG_JOINT_STATE_HPP_
#define TESTS_HOST_STUBS_ROS2_SENSOR_MSGS_MSG_JOINT_STATE_HPP_

#include <memory>
#include <string>
#include <vector>

namespace sensor_msgs
{
namespace msg
{

struct JointState
{
  using SharedPtr = std::shared_ptr<JointState>;
  std::vector<std::string> name;
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> effort;
};

}  // namespace msg
}  // namespace sensor_msgs

#endif  // TESTS_HOST_STUBS_ROS2_SENSOR_MSGS_MSG_JOINT_STATE_HPP_
