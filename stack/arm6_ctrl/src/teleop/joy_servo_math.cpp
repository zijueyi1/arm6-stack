// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.

#include "arm6_ctrl/joy_servo.hpp"

namespace arm6_ctrl
{

double applyDeadzone(double value, double deadzone)
{
    if (std::fabs(value) < deadzone) {
        return 0.0;
    }
    const double sign = value >= 0.0 ? 1.0 : -1.0;
    return sign * (std::fabs(value) - deadzone) / (1.0 - deadzone);
}

double shapeCommand(double value, double curve)
{
    value = std::clamp(value, -1.0, 1.0);
    curve = std::clamp(curve, 0.0, 1.0);
    return (1.0 - curve) * value + curve * value * value * value;
}

double moveToward(double current, double target, double max_delta)
{
    if (max_delta <= 0.0) {
        return target;
    }
    if (target > current + max_delta) {
        return current + max_delta;
    }
    if (target < current - max_delta) {
        return current - max_delta;
    }
    return target;
}

double maxAbs(const std::array<double, 6>& values)
{
    double result = 0.0;
    for (const double value : values) {
        result = std::max(result, std::fabs(value));
    }
    return result;
}

double joyAxis(const sensor_msgs::msg::Joy& joy, int axis)
{
    if (axis < 0 || static_cast<size_t>(axis) >= joy.axes.size()) {
        return 0.0;
    }
    return joy.axes[axis];
}

bool clampWorkspace(Eigen::Vector3d& point)
{
    bool clamped = false;
    auto clamp_one = [&](double& value, double low, double high) {
        if (value < low) {
            value = low;
            clamped = true;
        }
        if (value > high) {
            value = high;
            clamped = true;
        }
    };

    clamp_one(point.x(), WS_X_MIN, WS_X_MAX);
    clamp_one(point.y(), WS_Y_MIN, WS_Y_MAX);
    clamp_one(point.z(), WS_Z_MIN, WS_Z_MAX);

    const double radius = point.norm();
    if (radius > 1e-6 && radius < WS_R_MIN) {
        point *= WS_R_MIN / radius;
        clamped = true;
    }
    if (radius > WS_R_MAX) {
        point *= WS_R_MAX / radius;
        clamped = true;
    }
    return clamped;
}

Eigen::VectorXd dampedLeastSquares(
    const Eigen::MatrixXd& jacobian,
    const Eigen::VectorXd& task_velocity,
    double lambda)
{
    Eigen::MatrixXd jj_t = jacobian * jacobian.transpose();
    jj_t.diagonal().array() += lambda * lambda;
    return jacobian.transpose() * jj_t.ldlt().solve(task_velocity);
}

}  // namespace arm6_ctrl
