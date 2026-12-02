// SPDX-License-Identifier: MIT
// Lightweight MoveIt RobotTrajectory message stub for host tests.

#ifndef TESTS_HOST_STUBS_MOVEIT_MSGS_MSG_ROBOT_TRAJECTORY_HPP_
#define TESTS_HOST_STUBS_MOVEIT_MSGS_MSG_ROBOT_TRAJECTORY_HPP_

#include <string>
#include <vector>

namespace trajectory_msgs
{
namespace msg
{

struct JointTrajectoryPoint
{
  std::vector<double> positions;
  std::vector<double> velocities;
};

struct JointTrajectory
{
  std::vector<std::string> joint_names;
  std::vector<JointTrajectoryPoint> points;
};

}  // namespace msg
}  // namespace trajectory_msgs

namespace moveit_msgs
{
namespace msg
{

struct RobotTrajectory
{
  trajectory_msgs::msg::JointTrajectory joint_trajectory;
};

}  // namespace msg
}  // namespace moveit_msgs

#endif  // TESTS_HOST_STUBS_MOVEIT_MSGS_MSG_ROBOT_TRAJECTORY_HPP_
