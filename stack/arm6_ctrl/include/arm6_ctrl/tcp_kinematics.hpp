// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// Geometry for the tool-centre-point demo: where the tool actually is, and how
// to move three joints so that it stays where it is.
//
// Everything here needs a MoveIt RobotState and nothing else - no node, no
// publisher, no parameter server - which is what makes it testable and why it
// is not buried in main().

#ifndef ARM6_CTRL__TCP_KINEMATICS_HPP_
#define ARM6_CTRL__TCP_KINEMATICS_HPP_

#include <string>
#include <vector>

#include <Eigen/Dense>
#include <moveit/robot_model/joint_model_group.h>
#include <moveit/robot_state/robot_state.h>
#include <rclcpp/logger.hpp>

namespace arm6_ctrl
{

/// Joint6's frame sits on its own axis; the mesh face is 20.415 mm along local
/// +Y, so a point 10 mm in front of the face is 30.415 mm from the link frame.
constexpr double kTcpOffsetFromLink6 = 0.030415;
constexpr const char * kTcpLink = "link6_1_tcp";
constexpr const char * kEeLink = "link6_1";

/// Tool position in the model frame. Prefers the dedicated TCP link when the
/// URDF has one, falls back to the offset along the end-effector's local +Y.
Eigen::Vector3d getTcpPos(moveit::core::RobotState & st);

/// Damped-least-squares solve on a 3xN position Jacobian, built by finite
/// differences over `comp_joints`. Three joints against three position
/// constraints, so the system is exactly determined; the damping only matters
/// near singularities, which is precisely where an undamped solve explodes.
///
/// `dbg` and `dbg_id` exist because a failed waypoint with no numbers attached
/// is untraceable; they are optional and cost nothing when null.
bool solvePositionIK(
  moveit::core::RobotState & st,
  const Eigen::Vector3d & target_pos,
  const std::vector<std::string> & comp_joints,
  const moveit::core::JointModelGroup * jmg,
  double tol = 0.002,
  int max_iter = 300,
  rclcpp::Logger * dbg = nullptr,
  int dbg_id = -1);

/// One or more sine cycles sampled at `pts_per_cycle`, endpoints included so
/// consecutive waypoints close without a velocity step.
std::vector<double> makeSinSwing(
  double center, double amp, int pts_per_cycle, int cycles = 1, double phase = 0.0);

}  // namespace arm6_ctrl

#endif  // ARM6_CTRL__TCP_KINEMATICS_HPP_
