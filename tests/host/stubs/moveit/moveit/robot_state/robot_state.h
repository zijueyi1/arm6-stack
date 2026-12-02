// SPDX-License-Identifier: MIT
// Lightweight MoveIt RobotState stub with deterministic analytic FK for host tests.

#ifndef TESTS_HOST_STUBS_MOVEIT_ROBOT_STATE_ROBOT_STATE_H_
#define TESTS_HOST_STUBS_MOVEIT_ROBOT_STATE_ROBOT_STATE_H_

#include <Eigen/Dense>
#include "moveit/robot_model/joint_model_group.h"
#include "moveit/robot_model/robot_model.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace moveit
{
namespace core
{

class RobotState
{
public:
  explicit RobotState(RobotModelConstPtr model)
  : model_(std::move(model))
  {
    setToDefaultValues();
  }

  RobotState(const RobotState &) = default;
  RobotState & operator=(const RobotState &) = default;

  void setToDefaultValues()
  {
    positions_["Joint1"] = 0.0;
    positions_["Joint2"] = 0.2;
    positions_["Joint3"] = 0.3;
    positions_["Joint4"] = 0.1;
    positions_["Joint5"] = 0.0;
    positions_["Joint6"] = 0.0;
    update(true);
  }

  RobotModelConstPtr getRobotModel() const { return model_; }

  double getVariablePosition(const std::string & name) const
  {
    auto it = positions_.find(name);
    return it == positions_.end() ? 0.0 : it->second;
  }

  void setVariablePosition(const std::string & name, double v)
  {
    positions_[name] = v;
  }

  void enforceBounds(const JointModelGroup * jmg)
  {
    if (!jmg || !model_) {
      return;
    }
    for (const auto & jn : jmg->getVariableNames()) {
      const auto * jm = model_->getJointModel(jn);
      if (!jm || jm->getVariableBounds().empty()) {
        continue;
      }
      const auto & b = jm->getVariableBounds()[0];
      double & val = positions_[jn];
      val = std::max(b.min_position_, std::min(b.max_position_, val));
    }
  }

  void copyJointGroupPositions(const JointModelGroup * jmg, std::vector<double> & out) const
  {
    out.clear();
    if (!jmg) {
      return;
    }
    for (const auto & jn : jmg->getVariableNames()) {
      out.push_back(getVariablePosition(jn));
    }
  }

  void update(bool force = false)
  {
    (void)force;
    const double j1 = getVariablePosition("Joint1");
    const double j2 = getVariablePosition("Joint2");
    const double j3 = getVariablePosition("Joint3");
    const double j4 = getVariablePosition("Joint4");
    const double j5 = getVariablePosition("Joint5");
    const double r = 0.18 + 0.15 * std::sin(j3) - 0.05 * j2 + 0.04 * j5;
    const Eigen::Vector3d ee(
      r * std::sin(j1) + 0.10 * j4,
      r * std::cos(j1) - 0.030415,
      0.18 + 0.14 * std::sin(j2) + 0.12 * std::sin(j5) + 0.04 * std::cos(j3));
    ee_transform_ = Eigen::Isometry3d(ee, Eigen::Matrix3d::Identity());
    tcp_transform_ = Eigen::Isometry3d(
      ee + Eigen::Vector3d(0.0, 0.030415, 0.0), Eigen::Matrix3d::Identity());
  }

  Eigen::Isometry3d getGlobalLinkTransform(const LinkModel * link) const
  {
    if (link && link->getName() == "link6_1_tcp") {
      return tcp_transform_;
    }
    return ee_transform_;
  }

  Eigen::Isometry3d getGlobalLinkTransform(const std::string & name) const
  {
    if (name == "link6_1_tcp") {
      return tcp_transform_;
    }
    return ee_transform_;
  }

private:
  RobotModelConstPtr model_;
  std::unordered_map<std::string, double> positions_;
  Eigen::Isometry3d ee_transform_;
  Eigen::Isometry3d tcp_transform_;
};

}  // namespace core
}  // namespace moveit

#endif  // TESTS_HOST_STUBS_MOVEIT_ROBOT_STATE_ROBOT_STATE_H_
