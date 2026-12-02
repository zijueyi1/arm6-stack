// SPDX-License-Identifier: MIT
// Lightweight MoveIt RobotModel stub for host unit tests.

#ifndef TESTS_HOST_STUBS_MOVEIT_ROBOT_MODEL_ROBOT_MODEL_H_
#define TESTS_HOST_STUBS_MOVEIT_ROBOT_MODEL_ROBOT_MODEL_H_

#include "moveit/robot_model/joint_model_group.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace moveit
{
namespace core
{

struct VariableBounds
{
  double min_position_{-3.141592653589793};
  double max_position_{3.141592653589793};
};

class JointModel
{
public:
  explicit JointModel(VariableBounds b = {}) : bounds_{b} {}
  const std::vector<VariableBounds> & getVariableBounds() const { return bounds_; }

private:
  std::vector<VariableBounds> bounds_;
};

class LinkModel
{
public:
  explicit LinkModel(std::string name) : name_(std::move(name)) {}
  const std::string & getName() const { return name_; }

private:
  std::string name_;
};

class RobotModel
{
public:
  explicit RobotModel(bool has_tcp_link = true)
  : has_tcp_link_(has_tcp_link),
    tcp_link_("link6_1_tcp"),
    ee_link_("link6_1"),
    jmg_("arm6")
  {
    for (const auto & jn : jmg_.getVariableNames()) {
      joints_[jn] = JointModel(VariableBounds{-3.141592653589793, 3.141592653589793});
    }
  }

  void setHasTcpLink(bool v) { has_tcp_link_ = v; }

  const LinkModel * getLinkModel(const std::string & name) const
  {
    if (name == "link6_1_tcp") {
      return has_tcp_link_ ? &tcp_link_ : nullptr;
    }
    if (name == "link6_1") {
      return &ee_link_;
    }
    return nullptr;
  }

  const JointModelGroup * getJointModelGroup(const std::string &) const
  {
    return &jmg_;
  }

  const JointModel * getJointModel(const std::string & name) const
  {
    auto it = joints_.find(name);
    return it == joints_.end() ? nullptr : &it->second;
  }

private:
  bool has_tcp_link_;
  LinkModel tcp_link_;
  LinkModel ee_link_;
  JointModelGroup jmg_;
  std::unordered_map<std::string, JointModel> joints_;
};

using RobotModelPtr = std::shared_ptr<RobotModel>;
using RobotModelConstPtr = std::shared_ptr<const RobotModel>;

}  // namespace core
}  // namespace moveit

#endif  // TESTS_HOST_STUBS_MOVEIT_ROBOT_MODEL_ROBOT_MODEL_H_
