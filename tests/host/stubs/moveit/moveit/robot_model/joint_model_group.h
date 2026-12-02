// SPDX-License-Identifier: MIT
// Lightweight MoveIt JointModelGroup stub for host unit tests.

#ifndef TESTS_HOST_STUBS_MOVEIT_ROBOT_MODEL_JOINT_MODEL_GROUP_H_
#define TESTS_HOST_STUBS_MOVEIT_ROBOT_MODEL_JOINT_MODEL_GROUP_H_

#include <string>
#include <vector>

namespace moveit
{
namespace core
{

class JointModelGroup
{
public:
  explicit JointModelGroup(
    std::string name = "arm6",
    std::vector<std::string> joint_names = {
      "Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"
    })
  : name_(std::move(name)), joint_names_(std::move(joint_names))
  {}

  const std::string & getName() const { return name_; }
  const std::vector<std::string> & getVariableNames() const { return joint_names_; }

private:
  std::string name_;
  std::vector<std::string> joint_names_;
};

}  // namespace core
}  // namespace moveit

#endif  // TESTS_HOST_STUBS_MOVEIT_ROBOT_MODEL_JOINT_MODEL_GROUP_H_
