// SPDX-License-Identifier: MIT
// Lightweight MoveIt TimeOptimalTrajectoryGeneration stub for host tests.

#ifndef TESTS_HOST_STUBS_MOVEIT_TRAJECTORY_PROCESSING_TOTG_H_
#define TESTS_HOST_STUBS_MOVEIT_TRAJECTORY_PROCESSING_TOTG_H_

#include "moveit/robot_trajectory/robot_trajectory.h"

namespace trajectory_processing
{

class TimeOptimalTrajectoryGeneration
{
public:
  TimeOptimalTrajectoryGeneration(double = 0.025, double = 0.001) {}

  bool computeTimeStamps(
    robot_trajectory::RobotTrajectory &,
    double = 1.0,
    double = 1.0) const
  {
    return true;
  }
};

}  // namespace trajectory_processing

#endif  // TESTS_HOST_STUBS_MOVEIT_TRAJECTORY_PROCESSING_TOTG_H_
