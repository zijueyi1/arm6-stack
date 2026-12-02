// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// The forward path: what goes onto the bus.
//
// Position, velocity, hold-current and stop frames, plus the kp/kd scaling and
// the two feedforward terms. This unit never interprets a reply.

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

hardware_interface::return_type MoteusJointSystem::write(
    const rclcpp::Time &, const rclcpp::Duration &)
  {
    if (!active_) {
      return hardware_interface::return_type::OK;
    }
    if (consume_pending_gripper_command() && !send_gripper_command()) {
      return hardware_interface::return_type::ERROR;
    }
    return send_position_commands() ?
      hardware_interface::return_type::OK :
      hardware_interface::return_type::ERROR;
  }


bool MoteusJointSystem::send_position_commands(bool hold_current)
  {
    if (!transport_ || controllers_.empty()) {
      return false;
    }

    try {
      std::vector<mjbots::moteus::CanFdFrame> frames;
      frames.reserve(joints_.size());

      const double kp_scale = kp_des_ / kp_nominal_;
      const double kd_scale = kd_des_ / kd_nominal_;
      const bool velocity_mode = !hold_current && std::any_of(
        joints_.begin(), joints_.end(), [this](const Joint & joint) {
          return std::isfinite(joint.command_velocity) &&
                 std::fabs(joint.command_velocity) > velocity_command_epsilon_;
        });
      double j2 = 0.0;
      double j3 = 0.0;
      for (const auto & joint : joints_) {
        const double gravity_position =
          velocity_mode ? joint.state_position :
          (std::isfinite(joint.command_position) ? joint.command_position : joint.state_position);
        if (joint.motor_id == 2) {
          j2 = gravity_position;
        } else if (joint.motor_id == 3) {
          j3 = gravity_position;
        }
      }

      for (const auto & joint : joints_) {
        mjbots::moteus::PositionMode::Command cmd;
        const double position_rad = (hold_current || velocity_mode) ?
          std::numeric_limits<double>::quiet_NaN() :
          (std::isfinite(joint.command_position) ? joint.command_position : joint.state_position);
        const double velocity_rad_s = std::isfinite(joint.command_velocity) ?
          joint.command_velocity : 0.0;

        cmd.position = std::isfinite(position_rad) ?
          joint.direction * position_rad / kTwoPi :
          std::numeric_limits<double>::quiet_NaN();
        cmd.velocity = joint.direction * velocity_rad_s / kTwoPi;
        cmd.kp_scale = kp_scale;
        cmd.kd_scale = kd_scale;
        cmd.maximum_torque = max_torque_;
        if (std::isfinite(guard_timeout_s_) && guard_timeout_s_ > 0.0) {
          cmd.watchdog_timeout = guard_timeout_s_;
        }
        if (use_traj_limits_) {
          cmd.velocity_limit = velocity_limit_turns_s_;
          cmd.accel_limit = accel_limit_turns_s2_;
        }

        cmd.feedforward_torque = joint.feedforward_torque;
        if (joint.motor_id == 2 && grav_k2_ > 0.0) {
          cmd.feedforward_torque += grav_k2_ * std::cos(j2);
        } else if (joint.motor_id == 3 && grav_k2_ > 0.0 && grav_k3_ > 0.0) {
          cmd.feedforward_torque += grav_k3_ * std::cos(j2 + j3);
        }

        frames.push_back(
          controllers_.at(joint.motor_id)->MakePosition(
            cmd,
            &position_format_,
            query_feedback_on_write_ ? &query_format_ : nullptr));
      }

      std::vector<mjbots::moteus::CanFdFrame> replies;
      transport_->BlockingCycle(
        frames.data(), frames.size(), query_feedback_on_write_ ? &replies : nullptr);
      if (query_feedback_on_write_) {
        return handle_feedback_result(parse_and_update_replies(replies), "write") ==
          hardware_interface::return_type::OK;
      }
      return true;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger_, "ERR write-failed error=%s", e.what());
      return false;
    }
  }


bool MoteusJointSystem::send_hold_current_commands()
  {
    return send_position_commands(true);
  }


void MoteusJointSystem::send_stop_commands(const char * phase)
  {
    if (!transport_ || controllers_.empty()) {
      return;
    }
    try {
      std::vector<mjbots::moteus::CanFdFrame> frames;
      frames.reserve(controllers_.size());
      for (const auto & pair : controllers_) {
        frames.push_back(pair.second->MakeStop());
      }
      transport_->BlockingCycle(frames.data(), frames.size(), nullptr);
    } catch (const std::exception & e) {
      RCLCPP_WARN(logger_, "WARN stop-failed phase=%s error=%s", phase, e.what());
    }
  }


std::string MoteusJointSystem::transport_label() const
  {
    if (transport_type_ == "fdcanusb") {
      return fdcanusb_path_.empty() ? "auto fdcanusb" : fdcanusb_path_;
    }
    return can_interface_;
  }

}  // namespace arm6_hw
