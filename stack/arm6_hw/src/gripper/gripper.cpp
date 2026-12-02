// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// The optional second controller: the gripper on the same CAN bus.
//
// A subscription thread on one side, a single blocking CAN cycle on the other,
// and the mutex between them.

#include "arm6_hw/moteus_system.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "arm6_hw/param_util.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace arm6_hw
{

void MoteusJointSystem::start_gripper_subscription()
  {
    if (gripper_node_) {
      return;
    }

    gripper_node_ = std::make_shared<rclcpp::Node>("arm6_gripper_bridge");
    gripper_sub_ = gripper_node_->create_subscription<sensor_msgs::msg::JointState>(
      gripper_command_topic_, rclcpp::QoS(10),
      [this](sensor_msgs::msg::JointState::SharedPtr msg) {
        handle_gripper_message(*msg);
      });

    gripper_spin_thread_ = std::thread([this]() {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(gripper_node_);
      while (gripper_spin_running_ && rclcpp::ok()) {
        executor.spin_some(std::chrono::milliseconds(20));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      executor.remove_node(gripper_node_);
    });
  }


void MoteusJointSystem::stop_gripper_subscription()
  {
    gripper_spin_running_ = false;
    if (gripper_spin_thread_.joinable()) {
      gripper_spin_thread_.join();
    }
    gripper_sub_.reset();
    gripper_node_.reset();
    gripper_spin_running_ = true;
  }


void MoteusJointSystem::handle_gripper_message(const sensor_msgs::msg::JointState & msg)
  {
    if (msg.position.empty()) {
      RCLCPP_WARN(logger_, "WARN gripper-ignored reason=no_position");
      return;
    }
    if (!msg.name.empty() && msg.name[0] != gripper_joint_name_) {
      RCLCPP_WARN(
        logger_, "WARN gripper-ignored reason=joint_mismatch got=%s want=%s",
        msg.name[0].c_str(), gripper_joint_name_.c_str());
      return;
    }

    GripperCommand command;
    command.position = msg.position[0];
    command.torque = !msg.effort.empty() ? msg.effort[0] : gripper_default_torque_;
    {
      std::lock_guard<std::mutex> lock(gripper_mutex_);
      pending_gripper_command_ = command;
      pending_gripper_command_valid_ = true;
    }

    if (gripper_debug_) {
      RCLCPP_INFO(
        logger_,
        "INFO gripper-command position=%.3f torque=%.3f",
        command.position, command.torque);
    }
  }


bool MoteusJointSystem::consume_pending_gripper_command()
  {
    std::lock_guard<std::mutex> lock(gripper_mutex_);
    if (!pending_gripper_command_valid_) {
      return false;
    }
    gripper_command_to_send_ = pending_gripper_command_;
    pending_gripper_command_valid_ = false;
    return true;
  }


bool MoteusJointSystem::send_gripper_command()
  {
    if (!transport_ || !gripper_controller_) {
      RCLCPP_WARN(logger_, "WARN gripper-skipped reason=transport_not_ready");
      return false;
    }

    try {
      mjbots::moteus::PositionMode::Command cmd;
      cmd.position = gripper_direction_ * gripper_command_to_send_.position / kTwoPi;
      cmd.velocity = 0.0;
      cmd.kp_scale = grip_kp_scale_;
      cmd.kd_scale = grip_kd_scale_;
      cmd.maximum_torque = std::isfinite(gripper_command_to_send_.torque) ?
        gripper_command_to_send_.torque : gripper_default_torque_;
      if (std::isfinite(grip_guard_timeout_s_) && grip_guard_timeout_s_ > 0.0) {
        cmd.watchdog_timeout = grip_guard_timeout_s_;
      }

      auto frame = gripper_controller_->MakePosition(cmd, &gripper_position_format_);
      transport_->BlockingCycle(&frame, 1, nullptr);

      if (gripper_debug_) {
        RCLCPP_INFO(
          logger_,
          "INFO gripper-sent motor_id=%d position=%.3f torque=%.3f",
          gripper_motor_id_, gripper_command_to_send_.position, cmd.maximum_torque);
      }
      return true;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        logger_, "ERR gripper-failed motor_id=%d error=%s",
        gripper_motor_id_, e.what());
      return false;
    }
  }

}  // namespace arm6_hw
