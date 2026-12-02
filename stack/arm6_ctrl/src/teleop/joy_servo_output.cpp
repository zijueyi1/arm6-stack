// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// The six things this node sends or clears: a velocity command, a zero
// velocity, the fade-to-hold trajectory, the trajectory itself (topic or
// action), and the gripper command. Separated from the control loop because
// they answer a different question - "how do I tell the controller" - and the
// action fallback reads better without 500 lines of servo maths above it.

#include "arm6_ctrl/joy_stick_controller2.hpp"

#include <chrono>
#include <mutex>
#include <vector>

namespace arm6_ctrl
{

void JoyStickController2::resetMotionStateFromFeedback(bool clear_input)
{
  std::lock_guard<std::mutex> lock(joint_mutex_);
  command_q_ = current_q_;
  command_qd_.fill(0.0);
  last_target_q_ = current_q_;
  if (clear_input) {
      smoothed_cmd_.setZero();
  }
  speed_scale_cmd_ = SPEED_SCALES[speed_idx_];
  was_moving_ = false;
}

void JoyStickController2::publishHoldTrajectory(double hold_time)
{
  std::array<double, 6> hold_q;
  {
      std::lock_guard<std::mutex> lock(joint_mutex_);
      hold_q = current_q_;
  }

  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  trajectory.joint_names = JOINT_NAMES;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions.assign(hold_q.begin(), hold_q.end());
  if (publish_velocity_) {
      point.velocities.assign(6, 0.0);
  }
  point.time_from_start = rclcpp::Duration::from_seconds(hold_time);
  trajectory.points.push_back(point);
  publishTrajectoryCommand(trajectory);
}

void JoyStickController2::publishVelocityCommand(const std::array<double, 6>& qd)
{
  std_msgs::msg::Float64MultiArray command;
  command.data.assign(qd.begin(), qd.end());
  velocity_pub_->publish(command);
}

void JoyStickController2::publishZeroVelocity()
{
  std::array<double, 6> zero{};
  zero.fill(0.0);
  publishVelocityCommand(zero);
}

void JoyStickController2::publishTrajectoryCommand(const trajectory_msgs::msg::JointTrajectory& trajectory)
{
  if (command_mode_ == "topic") {
      trajectory_pub_->publish(trajectory);
      return;
  }

  if (!trajectory_action_client_) {
      trajectory_pub_->publish(trajectory);
      return;
  }

  if (!trajectory_action_client_->wait_for_action_server(std::chrono::milliseconds(0))) {
      if (!warned_action_unready_) {
          RCLCPP_WARN(
              get_logger(),
              "FollowJointTrajectory action server not ready, falling back to topic");
          warned_action_unready_ = true;
      }
      trajectory_pub_->publish(trajectory);
      return;
  }

  if (!pending_goal_active_) {
      pending_goal_active_ = true;
      FollowJointTrajectory::Goal goal;
      goal.trajectory = trajectory;
      auto options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
      options.goal_response_callback = [this](const auto&) {
          pending_goal_active_ = false;
      };
      options.result_callback = [this](const auto&) {
          pending_goal_active_ = false;
      };
      trajectory_action_client_->async_send_goal(goal, options);
  }
}

void JoyStickController2::publishGripperCommand(double position, const char* action)
{
  sensor_msgs::msg::JointState command;
  command.header.stamp = now();
  command.name.push_back(GRIPPER_JOINT_NAME);
  command.position.push_back(position);
  command.velocity.push_back(0.0);
  command.effort.push_back(gripper_torque_);
  gripper_pub_->publish(command);
  const size_t subscribers = gripper_pub_->get_subscription_count();
  RCLCPP_INFO(
      get_logger(),
      "gripper %s publish: joint=%s position=%.3frad velocity=0.000 torque=%.3fNm subscribers=%zu",
      action,
      GRIPPER_JOINT_NAME.c_str(),
      position,
      gripper_torque_,
      subscribers);
  if (gripper_debug_ && subscribers == 0) {
      RCLCPP_WARN(
          get_logger(),
          "gripper command has no subscribers on /arm6_gripper/command");
  }
}

}  // namespace arm6_ctrl
