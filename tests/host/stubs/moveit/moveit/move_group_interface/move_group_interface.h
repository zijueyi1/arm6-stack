// SPDX-License-Identifier: MIT
// Lightweight MoveGroupInterface stub for host tests of TCP controller CLI validation.

#ifndef TESTS_HOST_STUBS_MOVEIT_MOVE_GROUP_INTERFACE_H_
#define TESTS_HOST_STUBS_MOVEIT_MOVE_GROUP_INTERFACE_H_

#include "moveit/robot_model/robot_model.h"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"

#include <memory>
#include <string>

namespace moveit
{
namespace core
{

struct MoveItErrorCode
{
  enum Value
  {
    SUCCESS = 1,
    FAILURE = -1
  };
  int val{SUCCESS};
  MoveItErrorCode(int v = SUCCESS) : val(v) {}
  bool operator==(Value v) const { return val == static_cast<int>(v); }
  bool operator!=(Value v) const { return val != static_cast<int>(v); }
};

}  // namespace core

namespace planning_interface
{

class MoveGroupInterface
{
public:
  struct Plan
  {
    moveit_msgs::msg::RobotTrajectory trajectory_;
  };

  MoveGroupInterface(const rclcpp::Node::SharedPtr &, const std::string &)
  : model_(std::make_shared<moveit::core::RobotModel>(true))
  {}

  void setPlanningTime(double) {}
  void setMaxVelocityScalingFactor(double) {}
  void setMaxAccelerationScalingFactor(double) {}
  void setEndEffectorLink(const std::string &) {}
  moveit::core::RobotModelConstPtr getRobotModel() const { return model_; }
  void setPoseTarget(const geometry_msgs::msg::Pose &) {}
  void setNamedTarget(const std::string &) {}

  moveit::core::MoveItErrorCode plan(Plan & p) const
  {
    p.trajectory_.joint_trajectory.joint_names = {
      "Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"
    };
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = {0.0, 0.2, 0.3, 0.1, 0.0, 0.0};
    p.trajectory_.joint_trajectory.points = {pt};
    return moveit::core::MoveItErrorCode::SUCCESS;
  }

  moveit::core::MoveItErrorCode execute(const Plan &) const
  {
    return moveit::core::MoveItErrorCode::SUCCESS;
  }

private:
  moveit::core::RobotModelPtr model_;
};

}  // namespace planning_interface
}  // namespace moveit

#endif  // TESTS_HOST_STUBS_MOVEIT_MOVE_GROUP_INTERFACE_H_
