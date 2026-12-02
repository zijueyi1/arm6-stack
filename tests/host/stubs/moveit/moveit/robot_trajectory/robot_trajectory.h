// SPDX-License-Identifier: MIT
// Lightweight MoveIt RobotTrajectory wrapper stub for host tests.

#ifndef TESTS_HOST_STUBS_MOVEIT_ROBOT_TRAJECTORY_ROBOT_TRAJECTORY_H_
#define TESTS_HOST_STUBS_MOVEIT_ROBOT_TRAJECTORY_ROBOT_TRAJECTORY_H_

#include "moveit/robot_model/robot_model.h"
#include "moveit/robot_state/robot_state.h"
#include "moveit_msgs/msg/robot_trajectory.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace robot_trajectory
{

class RobotTrajectory
{
public:
  RobotTrajectory(const moveit::core::RobotModelConstPtr & model, const std::string & group)
  : model_(model), group_(group)
  {}

  void addSuffixWayPoint(const moveit::core::RobotState & state, double dt)
  {
    waypoints_.push_back(state);
    durations_.push_back(dt);
  }

  std::size_t getWayPointCount() const { return waypoints_.size(); }

  double getWayPointDurationFromStart(std::size_t idx) const
  {
    return idx < durations_.size() ? 0.01 * static_cast<double>(idx) : 0.0;
  }

  void getRobotTrajectoryMsg(moveit_msgs::msg::RobotTrajectory & msg) const
  {
    const auto * jmg = model_->getJointModelGroup(group_);
    msg.joint_trajectory.joint_names = jmg->getVariableNames();
    msg.joint_trajectory.points.clear();
    for (const auto & st : waypoints_) {
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      st.copyJointGroupPositions(jmg, pt.positions);
      msg.joint_trajectory.points.push_back(std::move(pt));
    }
  }

private:
  moveit::core::RobotModelConstPtr model_;
  std::string group_;
  std::vector<moveit::core::RobotState> waypoints_;
  std::vector<double> durations_;
};

}  // namespace robot_trajectory

#endif  // TESTS_HOST_STUBS_MOVEIT_ROBOT_TRAJECTORY_ROBOT_TRAJECTORY_H_
