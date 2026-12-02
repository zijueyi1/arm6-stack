// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// Settings and the pure helpers behind the Cartesian joystick servo.
//
// None of this touches a node, a publisher or a clock: deadzone shaping, the
// workspace box and the damped-least-squares solve are functions of numbers and
// of one Joy message. They lived in an anonymous namespace inside the
// controller, which made them unreachable from a test and invisible in review;
// here they are a unit that can be read on its own.

#ifndef ARM6_CTRL__JOY_SERVO_HPP_
#define ARM6_CTRL__JOY_SERVO_HPP_

#include <Eigen/Dense>
#include <sensor_msgs/msg/joy.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace arm6_ctrl
{

// Every knob the node exposes has a default here, so the constructor and the
// declared parameter share one number. They were `static constexpr` in an
// anonymous namespace; `inline constexpr` keeps them const-folded while making
// them legal to define once in a header.
inline constexpr double DEADZONE = 0.10;
inline constexpr double DEF_LINEAR_STEP = 0.0008;      // m/control cycle
inline constexpr double DEF_ANGULAR_STEP = 0.012;      // rad/control cycle
inline constexpr double DEF_CONTROL_RATE = 100.0;      // Hz
inline constexpr double DEF_SMOOTH_ALPHA = 0.35;
inline constexpr double DEF_INPUT_SLEW = 8.0;          // normalized input/s
inline constexpr double DEF_INPUT_CURVE = 0.25;        // 0=linear, 1=cubic
inline constexpr double DEF_DLS_LAMBDA = 0.035;
inline constexpr double DEF_CART_KP = 10.0;            // Cartesian position servo gain
inline constexpr double DEF_ORIENT_KP = 5.0;           // Cartesian orientation lock gain
inline constexpr double DEF_MAX_JOINT_VEL = 0.60;      // rad/s
inline constexpr double DEF_MAX_JOINT_ACC = 2.20;      // rad/s^2
inline constexpr double DEF_FOLLOW_ERR = 0.18;         // rad
inline constexpr double DEF_SPEED_TAU = 0.08;          // s
inline constexpr double DEF_TRAJECTORY_TIME = 0.02;    // s
inline constexpr double DEF_TRAJECTORY_HORIZON = 0.10; // s
inline constexpr int DEF_TRAJECTORY_POINTS = 10;
inline constexpr double DEF_PUBLISH_PERIOD = 0.01;     // s
inline constexpr double STOP_CMD_EPS = 0.010;
inline constexpr double STOP_HOLD_TIME = 0.08;         // s
inline constexpr int STOP_FADE_CYCLES = 6;
inline constexpr double STOP_FADE_SCALES[STOP_FADE_CYCLES] =
    {0.55, 0.33, 0.20, 0.12, 0.06, 0.0};
inline constexpr double DEFAULT_TCP_OFFSET_Y = 0.030415;

inline constexpr double WS_X_MIN = -0.25;
inline constexpr double WS_X_MAX = 0.25;
inline constexpr double WS_Y_MIN = 0.05;
inline constexpr double WS_Y_MAX = 0.35;
inline constexpr double WS_Z_MIN = 0.01;
inline constexpr double WS_Z_MAX = 0.40;
inline constexpr double WS_R_MIN = 0.08;
inline constexpr double WS_R_MAX = 0.35;

inline constexpr int BTN_L3 = 9;
inline constexpr int BTN_R3 = 10;

inline const std::vector<std::string> JOINT_NAMES =
    {"Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"};
inline const std::string GRIPPER_JOINT_NAME = "Joint7";
inline const std::string DEFAULT_EE_LINK = "link6_1";

/// Stick deadzone: subtracted and rescaled, so the response starts at zero and
/// still reaches one at full deflection.
double applyDeadzone(double value, double deadzone);

/// Blend between a linear and a cubic response. `curve` is clamped to [0, 1].
double shapeCommand(double value, double curve);

/// Move `current` toward `target` by at most `max_delta`.
double moveToward(double current, double target, double max_delta);

/// Largest magnitude in a six-joint vector; used for the velocity ceilings.
double maxAbs(const std::array<double, 6> & values);

/// Read one axis, tolerating a Joy message shorter than the mapping expects.
double joyAxis(const sensor_msgs::msg::Joy & joy, int axis);

/// Clamp a Cartesian target into the reachable box and the inner/outer radius
/// band. Returns true when the point was changed, so the caller can warn.
bool clampWorkspace(Eigen::Vector3d & point);

/// Damped least squares: J^T (J J^T + lambda^2 I)^-1 * task.
Eigen::VectorXd dampedLeastSquares(
  const Eigen::MatrixXd & jacobian,
  const Eigen::VectorXd & task_velocity,
  double lambda);

}  // namespace arm6_ctrl

#endif  // ARM6_CTRL__JOY_SERVO_HPP_
