// SPDX-License-Identifier: MIT
// Host behavioral tests for stack/arm6_ctrl/src/tcp/tcp_kinematics.cpp.

#include "arm6_ctrl/tcp_kinematics.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace
{

void test_make_sin_swing_bounds_and_periodicity()
{
  // Invalid pts_per_cycle / cycles must return empty safely (no div-by-zero / NaN).
  assert(arm6_ctrl::makeSinSwing(0.0, 0.4, 0, 1, 0.0).empty());
  assert(arm6_ctrl::makeSinSwing(0.0, 0.4, -5, 2, 0.0).empty());
  assert(arm6_ctrl::makeSinSwing(0.0, 0.4, 10, 0, 0.0).empty());
  assert(arm6_ctrl::makeSinSwing(0.0, 0.4, 10, -3, 0.0).empty());

  const auto seq = arm6_ctrl::makeSinSwing(1.25, 0.5, 8, 2, 0.0);
  assert(seq.size() == 17);
  for (double v : seq) {
    assert(std::isfinite(v));
    assert(v >= 0.749999 && v <= 1.750001);
  }
  assert(std::fabs(seq.front() - 1.25) < 1e-12);
  assert(std::fabs(seq[8] - 1.25) < 1e-12);
  assert(std::fabs(seq.back() - 1.25) < 1e-12);
  assert(std::fabs(seq[2] - 1.75) < 1e-12);
  assert(std::fabs(seq[6] - 0.75) < 1e-12);
}

void test_get_tcp_pos_with_and_without_dedicated_tcp_link()
{
  auto model_with_tcp = std::make_shared<moveit::core::RobotModel>(true);
  moveit::core::RobotState st_with_tcp(model_with_tcp);
  const Eigen::Vector3d p_tcp = arm6_ctrl::getTcpPos(st_with_tcp);

  auto model_without_tcp = std::make_shared<moveit::core::RobotModel>(false);
  moveit::core::RobotState st_without_tcp(model_without_tcp);
  const Eigen::Vector3d p_fallback = arm6_ctrl::getTcpPos(st_without_tcp);

  assert((p_tcp - p_fallback).norm() < 1e-12);
}

void test_solve_position_ik_convergence_and_unreachable_bounds()
{
  auto model = std::make_shared<moveit::core::RobotModel>(true);
  const auto * jmg = model->getJointModelGroup("arm6");
  moveit::core::RobotState st(model);

  const Eigen::Vector3d initial = arm6_ctrl::getTcpPos(st);
  const Eigen::Vector3d reachable = initial + Eigen::Vector3d(0.03, -0.02, 0.02);
  const std::vector<std::string> comp_joints = {"Joint3", "Joint4", "Joint5"};

  const bool ok = arm6_ctrl::solvePositionIK(st, reachable, comp_joints, jmg, 0.002, 200);
  assert(ok);
  const double err = (reachable - arm6_ctrl::getTcpPos(st)).norm();
  assert(err < 0.002);

  // Out-of-reach target must return false cleanly with finite bounded joint angles.
  const Eigen::Vector3d unreachable(10.0, 10.0, 10.0);
  const bool fail_ok = arm6_ctrl::solvePositionIK(st, unreachable, comp_joints, jmg, 0.002, 50);
  assert(!fail_ok);
  for (const auto & jn : comp_joints) {
    assert(std::isfinite(st.getVariablePosition(jn)));
  }
}

}  // namespace

int main()
{
  test_make_sin_swing_bounds_and_periodicity();
  test_get_tcp_pos_with_and_without_dedicated_tcp_link();
  test_solve_position_ik_convergence_and_unreachable_bounds();
  std::cout << "test_tcp_kinematics: OK" << std::endl;
  return 0;
}
