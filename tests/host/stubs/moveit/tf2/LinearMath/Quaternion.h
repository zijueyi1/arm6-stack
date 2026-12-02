// SPDX-License-Identifier: MIT
// Lightweight tf2 Quaternion and geometry_msgs stubs for host tests.

#ifndef TESTS_HOST_STUBS_MOVEIT_TF2_QUATERNION_H_
#define TESTS_HOST_STUBS_MOVEIT_TF2_QUATERNION_H_

namespace geometry_msgs
{
namespace msg
{

struct Point
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Quaternion
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

struct Pose
{
  Point position;
  Quaternion orientation;
};

}  // namespace msg
}  // namespace geometry_msgs

namespace tf2
{

class Quaternion
{
public:
  void setRPY(double, double, double) {}
  void normalize() {}
};

}  // namespace tf2

#endif  // TESTS_HOST_STUBS_MOVEIT_TF2_QUATERNION_H_
