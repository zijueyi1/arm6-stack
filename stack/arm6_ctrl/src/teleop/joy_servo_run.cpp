// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// The control loop, on its own because it is one long function with a clear
// job: read the pad, integrate a Cartesian target, solve, publish. It spawns a
// spin thread and a MoveGroupInterface, which is why it is not in the
// constructor with the parameter reading.

#include "arm6_ctrl/joy_stick_controller2.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace arm6_ctrl
{

void JoyStickController2::run()
{

  auto log = get_logger();
  trajectory_action_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
      shared_from_this(), action_name_);

  RCLCPP_INFO(log, "Initializing MoveIt model...");
  auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
      shared_from_this(), "arm6");
  move_group->setPlanningTime(3.0);
  move_group->setMaxVelocityScalingFactor(vel_scaling_);
  move_group->setMaxAccelerationScalingFactor(acc_scaling_);
  move_group->setEndEffectorLink(end_effector_link_);
  move_group->setPoseReferenceFrame("base_link");

  geometry_msgs::msg::Pose initial_pose;
  initial_pose.position.x = 0.0;
  initial_pose.position.y = 0.22;
  initial_pose.position.z = 0.21;
  tf2::Quaternion initial_q;
  initial_q.setRPY(-M_PI_2, 0.0, 0.0);
  initial_q.normalize();
  initial_pose.orientation = tf2::toMsg(initial_q);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (move_to_initial_pose_) {
      RCLCPP_INFO(log, "Moving to initial pose...");
      move_group->setPoseTarget(initial_pose);
      if (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
          move_group->execute(plan);
      } else {
          RCLCPP_WARN(log, "Initial pose planning failed, starting from current state");
      }
  }

  auto model = move_group->getRobotModel();
  auto joint_model_group = model->getJointModelGroup("arm6");
  auto* ee_link = model->getLinkModel(end_effector_link_);
  if (!joint_model_group || !ee_link) {
      RCLCPP_ERROR(log, "Missing joint group or end effector link: %s", end_effector_link_.c_str());
      return;
  }
  const Eigen::Vector3d tcp_offset_local(0.0, tcp_offset_y_, 0.0);

  while (rclcpp::ok() && !has_joints_) {
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  resetMotionStateFromFeedback(true);
  auto state = std::make_shared<moveit::core::RobotState>(model);
  state->setJointGroupPositions(
      joint_model_group,
      std::vector<double>(command_q_.begin(), command_q_.end()));
  state->update(true);

  bool target_valid = false;
  Eigen::Vector3d cartesian_target = Eigen::Vector3d::Zero();
  Eigen::Matrix3d orientation_target = Eigen::Matrix3d::Identity();
  bool orientation_valid = false;
  int stop_phase = 0;

  std::atomic<bool> spin_ok{true};
  std::thread spin_thread([this, &spin_ok]() {
      while (spin_ok && rclcpp::ok()) {
          rclcpp::spin_some(shared_from_this());
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
  });

  RCLCPP_INFO(log, "============================================");
  RCLCPP_INFO(log, "  joy_stick_controller2 ready");
  RCLCPP_INFO(log, "  Translation mode: base_link straight-line XYZ servo");
  RCLCPP_INFO(log, "  A=mode Y/Back=speed B=home X=initial Start=exit");
  RCLCPP_INFO(log, "============================================");

  auto previous_time = std::chrono::steady_clock::now();
  auto next_tick = previous_time;
  const auto control_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / control_rate_));
  const auto publish_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(publish_period_));
  auto next_publish_time = previous_time;

  auto wait_next_tick = [&]() {
      next_tick += control_period;
      const auto now_time = std::chrono::steady_clock::now();
      if (next_tick > now_time) {
          std::this_thread::sleep_until(next_tick);
      } else {
          next_tick = now_time;
      }
  };

  bool prev_a = false;
  bool prev_y = false;
  bool prev_back = false;
  bool prev_l3 = false;
  bool prev_r3 = false;

  while (rclcpp::ok()) {
      const auto now_time = std::chrono::steady_clock::now();
      double dt = std::chrono::duration<double>(now_time - previous_time).count();
      previous_time = now_time;
      dt = std::clamp(dt, 0.001, 0.05);

      if (!has_joy_) {
          wait_next_tick();
          continue;
      }

      sensor_msgs::msg::Joy joy;
      {
          std::lock_guard<std::mutex> lock(joy_mutex_);
          joy = joy_;
      }

      if (joy.buttons.size() > 7) {
          if (joy.buttons[7]) {
              RCLCPP_INFO(log, "Start: exit and return home");
              jog_active_ = false;
              stop_phase = 0;
              resetMotionStateFromFeedback(true);
              orientation_valid = false;
              publishHoldTrajectory(STOP_HOLD_TIME);
              publishZeroVelocity();
              std::this_thread::sleep_for(std::chrono::milliseconds(120));
              break;
          }

          if (joy.buttons[1]) {
              RCLCPP_WARN(log, "B: return home");
              jog_active_ = false;
              stop_phase = 0;
              resetMotionStateFromFeedback(true);
              target_valid = false;
              orientation_valid = false;
              publishHoldTrajectory(STOP_HOLD_TIME);
              publishZeroVelocity();
              std::this_thread::sleep_for(std::chrono::milliseconds(150));
              move_group->setStartStateToCurrentState();
              move_group->setNamedTarget("home");
              if (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
                  move_group->execute(plan);
              }
              resetMotionStateFromFeedback(true);
              jog_active_ = true;
              previous_time = next_tick = std::chrono::steady_clock::now();
              continue;
          }

          if (joy.buttons[2]) {
              RCLCPP_INFO(log, "X: move to initial pose");
              jog_active_ = false;
              stop_phase = 0;
              resetMotionStateFromFeedback(true);
              target_valid = false;
              orientation_valid = false;
              publishHoldTrajectory(STOP_HOLD_TIME);
              publishZeroVelocity();
              std::this_thread::sleep_for(std::chrono::milliseconds(150));
              move_group->setStartStateToCurrentState();
              move_group->setPoseTarget(initial_pose);
              if (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
                  move_group->execute(plan);
              }
              resetMotionStateFromFeedback(true);
              jog_active_ = true;
              previous_time = next_tick = std::chrono::steady_clock::now();
              continue;
          }

          const bool a = joy.buttons[0];
          if (a && !prev_a) {
              mode_translation_ = !mode_translation_;
              smoothed_cmd_.setZero();
              target_valid = false;
              orientation_valid = false;
              stop_phase = 0;
              RCLCPP_INFO(log, "Mode: %s", mode_translation_ ? "translation" : "rotation");
          }
          prev_a = a;

          const bool y = joy.buttons[3];
          if (y && !prev_y && speed_idx_ < static_cast<int>(SPEED_SCALES.size()) - 1) {
              ++speed_idx_;
              RCLCPP_INFO(log, "Speed: %.0f%%", SPEED_SCALES[speed_idx_] * 100.0);
          }
          prev_y = y;

          const bool back = joy.buttons[6];
          if (back && !prev_back && speed_idx_ > 0) {
              --speed_idx_;
              RCLCPP_INFO(log, "Speed: %.0f%%", SPEED_SCALES[speed_idx_] * 100.0);
          }
          prev_back = back;

          const bool l3 = joy.buttons.size() > BTN_L3 && joy.buttons[BTN_L3];
          if (l3 && !prev_l3) {
              if (gripper_debug_) {
                  RCLCPP_INFO(
                      log,
                      "gripper button L3 pressed: button_count=%zu axis_count=%zu",
                      joy.buttons.size(),
                      joy.axes.size());
              }
              publishGripperCommand(gripper_open_pos_, "open");
          }
          prev_l3 = l3;

          const bool r3 = joy.buttons.size() > BTN_R3 && joy.buttons[BTN_R3];
          if (r3 && !prev_r3) {
              if (gripper_debug_) {
                  RCLCPP_INFO(
                      log,
                      "gripper button R3 pressed: button_count=%zu axis_count=%zu",
                      joy.buttons.size(),
                      joy.axes.size());
              }
              publishGripperCommand(gripper_close_pos_, "close");
          }
          prev_r3 = r3;
      }

      if (!jog_active_) {
          wait_next_tick();
          continue;
      }

      Eigen::VectorXd raw = Eigen::VectorXd::Zero(6);
      if (!joy.axes.empty()) {
          const double axis_x = sign_x_ * applyDeadzone(joyAxis(joy, axis_x_), DEADZONE);
          const double axis_y = sign_y_ * applyDeadzone(joyAxis(joy, axis_y_), DEADZONE);
          double axis_z = sign_z_ * applyDeadzone(joyAxis(joy, axis_z_), DEADZONE);
          if (std::fabs(axis_z) < STOP_CMD_EPS) {
              axis_z = sign_z_ * applyDeadzone(joyAxis(joy, axis_z_alt_), DEADZONE);
          }
          const double axis_yaw = applyDeadzone(joyAxis(joy, axis_yaw_), DEADZONE);

          const double lt = (1.0 - joyAxis(joy, 2)) / 2.0;
          const double rt = (1.0 - joyAxis(joy, 5)) / 2.0;
          const double roll = lt - rt;

          double pitch = 0.0;
          if (joy.buttons.size() > 5) {
              if (joy.buttons[4]) {
                  pitch += 0.65;
              }
              if (joy.buttons[5]) {
                  pitch -= 0.65;
              }
          }

          double fine_x = 0.0;
          double fine_z = 0.0;
          if (joy.axes.size() > 7) {
              fine_x = applyDeadzone(joy.axes[6], 0.5) * 0.25;
              fine_z = applyDeadzone(joy.axes[7], 0.5) * 0.25;
          }

          if (mode_translation_) {
              raw[0] = axis_x + fine_x;
              raw[1] = axis_y;
              raw[2] = axis_z + fine_z;
          } else {
              raw[0] = (axis_x + fine_x) * 0.25;
              raw[1] = axis_y * 0.25;
              raw[2] = (axis_z + fine_z) * 0.35;
              raw[3] = roll;
              raw[4] = pitch;
              raw[5] = axis_yaw;
          }

          if (joy_debug_) {
              RCLCPP_INFO_THROTTLE(
                  log,
                  *get_clock(),
                  1000,
                  "joy axes raw: a0=%.2f a1=%.2f a2=%.2f a3=%.2f a4=%.2f a5=%.2f a6=%.2f a7=%.2f cmd=(%.2f, %.2f, %.2f)",
                  joyAxis(joy, 0),
                  joyAxis(joy, 1),
                  joyAxis(joy, 2),
                  joyAxis(joy, 3),
                  joyAxis(joy, 4),
                  joyAxis(joy, 5),
                  joyAxis(joy, 6),
                  joyAxis(joy, 7),
                  raw[0],
                  raw[1],
                  raw[2]);
          }
      }

      for (int i = 0; i < 6; ++i) {
          raw[i] = shapeCommand(raw[i], input_curve_);
      }

      const bool has_motion_cmd = raw.lpNorm<Eigen::Infinity>() >= STOP_CMD_EPS;
      if (!has_motion_cmd) {
          if (was_moving_) {
              if (stop_phase < STOP_FADE_CYCLES) {
                  std::array<double, 6> fade_qd;
                  {
                      std::lock_guard<std::mutex> lock(joint_mutex_);
                      fade_qd = command_qd_;
                  }
                  const double fade_scale = STOP_FADE_SCALES[stop_phase];
                  for (double& value : fade_qd) {
                      value *= fade_scale;
                  }
                  publishVelocityCommand(fade_qd);
                  ++stop_phase;
                  wait_next_tick();
                  continue;
              }

              resetMotionStateFromFeedback(true);
              target_valid = false;
              orientation_valid = false;
              publishZeroVelocity();
              publishHoldTrajectory(STOP_HOLD_TIME);
              stop_phase = 0;
          } else {
              smoothed_cmd_.setZero();
              target_valid = false;
              stop_phase = 0;
          }
          wait_next_tick();
          continue;
      }
      stop_phase = 0;

      const double filter_alpha = std::clamp(
          1.0 - std::pow(1.0 - smooth_alpha_, dt * control_rate_), 0.0, 1.0);
      const double max_input_delta = input_slew_ * dt;
      for (int i = 0; i < 6; ++i) {
          const double filtered = smoothed_cmd_[i] + filter_alpha * (raw[i] - smoothed_cmd_[i]);
          smoothed_cmd_[i] = moveToward(smoothed_cmd_[i], filtered, max_input_delta);
      }

      std::array<double, 6> feedback_q;
      {
          std::lock_guard<std::mutex> lock(joint_mutex_);
          feedback_q = current_q_;
      }

      state->setJointGroupPositions(
          joint_model_group,
          std::vector<double>(feedback_q.begin(), feedback_q.end()));
      state->update(true);

      const auto ee_tf = state->getGlobalLinkTransform(end_effector_link_);
      Eigen::Vector3d current_pos =
          ee_tf.translation() + ee_tf.rotation() * tcp_offset_local;
      const Eigen::Matrix3d current_rot = ee_tf.rotation();
      if (!target_valid) {
          cartesian_target = current_pos;
          target_valid = true;
      }
      if (!orientation_valid) {
          orientation_target = current_rot;
          orientation_valid = true;
      }

      const double target_speed_scale = SPEED_SCALES[speed_idx_];
      if (speed_tau_ > 1e-6) {
          const double alpha = std::clamp(1.0 - std::exp(-dt / speed_tau_), 0.0, 1.0);
          speed_scale_cmd_ += alpha * (target_speed_scale - speed_scale_cmd_);
      } else {
          speed_scale_cmd_ = target_speed_scale;
      }

      Eigen::Vector3d user_linear_velocity(
          smoothed_cmd_[0] * linear_speed_ * speed_scale_cmd_,
          smoothed_cmd_[1] * linear_speed_ * speed_scale_cmd_,
          smoothed_cmd_[2] * linear_speed_ * speed_scale_cmd_);

      cartesian_target += user_linear_velocity * dt;
      if (clampWorkspace(cartesian_target)) {
          RCLCPP_WARN_THROTTLE(log, *get_clock(), 2500, "Workspace boundary");
      }

      Eigen::Vector3d position_error = cartesian_target - current_pos;
      Eigen::Vector3d linear_task_velocity =
          user_linear_velocity + cartesian_kp_ * position_error;

      const double max_linear_speed = std::max(0.01, linear_speed_ * speed_scale_cmd_ * 1.8);
      const double linear_norm = linear_task_velocity.norm();
      if (linear_norm > max_linear_speed) {
          linear_task_velocity *= max_linear_speed / linear_norm;
      }

      Eigen::MatrixXd jacobian;
      state->getJacobian(joint_model_group, ee_link, tcp_offset_local, jacobian);

      Eigen::VectorXd target_qd = Eigen::VectorXd::Zero(6);
      if (mode_translation_) {
          Eigen::Matrix3d rot_error = orientation_target * current_rot.transpose();
          Eigen::AngleAxisd aa(rot_error);
          Eigen::Vector3d angular_task_velocity = Eigen::Vector3d::Zero();
          if (std::isfinite(aa.angle()) && aa.angle() > 1e-6) {
              angular_task_velocity = orientation_kp_ * aa.axis() * aa.angle();
          }

          Eigen::VectorXd task = Eigen::VectorXd::Zero(6);
          task << linear_task_velocity.x(),
                  linear_task_velocity.y(),
                  linear_task_velocity.z(),
                  angular_task_velocity.x(),
                  angular_task_velocity.y(),
                  angular_task_velocity.z();
          target_qd = dampedLeastSquares(jacobian, task, dls_lambda_);
      } else {
          Eigen::VectorXd task = Eigen::VectorXd::Zero(6);
          task[0] = linear_task_velocity.x();
          task[1] = linear_task_velocity.y();
          task[2] = linear_task_velocity.z();
          task[3] = smoothed_cmd_[3] * angular_speed_ * speed_scale_cmd_;
          task[4] = smoothed_cmd_[4] * angular_speed_ * speed_scale_cmd_;
          task[5] = smoothed_cmd_[5] * angular_speed_ * speed_scale_cmd_;
          target_qd = dampedLeastSquares(jacobian, task, dls_lambda_);
      }

      double target_qd_max = target_qd.lpNorm<Eigen::Infinity>();
      if (target_qd_max > max_joint_vel_) {
          target_qd *= max_joint_vel_ / target_qd_max;
      }

      const double max_qd_delta = max_joint_acc_ * dt;
      for (int i = 0; i < 6; ++i) {
          command_qd_[i] = moveToward(command_qd_[i], target_qd[i], max_qd_delta);
      }

      double command_qd_max = maxAbs(command_qd_);
      if (command_qd_max > max_joint_vel_) {
          const double scale = max_joint_vel_ / command_qd_max;
          for (double& value : command_qd_) {
              value *= scale;
          }
          command_qd_max = max_joint_vel_;
      }

      const double command_dt = dt;
      std::vector<double> target_q(6);
      for (int i = 0; i < 6; ++i) {
          target_q[i] = feedback_q[i] + command_qd_[i] * command_dt;
      }

      state->setJointGroupPositions(joint_model_group, target_q);
      state->enforceBounds(joint_model_group);
      state->update(true);
      state->copyJointGroupPositions(joint_model_group, target_q);

      {
          std::lock_guard<std::mutex> lock(joint_mutex_);
          for (int i = 0; i < 6; ++i) {
              command_qd_[i] = (target_q[i] - feedback_q[i]) / std::max(command_dt, 1e-4);
              command_q_[i] = target_q[i];
              last_target_q_[i] = target_q[i];
          }
      }
      was_moving_ = true;

      if (now_time >= next_publish_time) {
          next_publish_time = now_time + publish_period;
          publishVelocityCommand(command_qd_);
      }

      double joint_error_norm = 0.0;
      for (int i = 0; i < 6; ++i) {
          joint_error_norm = std::max(
              joint_error_norm,
              std::fabs(target_q[i] - feedback_q[i]));
      }

      RCLCPP_INFO_THROTTLE(
          log,
          *get_clock(),
          2000,
          "%s target=(%.3f, %.3f, %.3f) err=%.1fmm |qd|=%.3f dq=%.4f speed=%.0f%% qerr=%.3f",
          mode_translation_ ? "translation" : "rotation",
          cartesian_target.x(),
          cartesian_target.y(),
          cartesian_target.z(),
          position_error.norm() * 1000.0,
          command_qd_max,
          command_qd_max * trajectory_time_,
          speed_scale_cmd_ * 100.0,
          joint_error_norm);

      wait_next_tick();
  }

  if (rclcpp::ok()) {
      RCLCPP_INFO(log, "Returning home...");
      move_group->setStartStateToCurrentState();
      move_group->setNamedTarget("home");
      if (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
          move_group->execute(plan);
      }
  }

  spin_ok = false;
  if (spin_thread.joinable()) {
      spin_thread.join();
  }
  RCLCPP_INFO(log, "joy_stick_controller2 exited");
}

}  // namespace arm6_ctrl
