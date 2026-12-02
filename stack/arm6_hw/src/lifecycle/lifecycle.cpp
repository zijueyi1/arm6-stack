// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// Lifecycle and interface export: when the plugin is allowed to touch the bus.
//
// Nothing here decides what a frame means; it sequences the layers, sets up
// the Moteus controllers and hands the ros2_control state/command pointers to
// the framework. The startup feedback gate lives in startup.cpp.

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

#include "pluginlib/class_list_macros.hpp"

namespace arm6_hw
{

hardware_interface::CallbackReturn MoteusJointSystem::on_init(
    const hardware_interface::HardwareInfo & hardware_info)
  {
    if (hardware_interface::SystemInterface::on_init(hardware_info) !=
      hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }

    const auto & hp = info_.hardware_parameters;
    transport_type_ = get_param(hp, "transport", "socketcan");
    can_interface_ = get_param(hp, "can_interface", "can0");
    fdcanusb_path_ = get_param(hp, "fdcanusb_path", "");
    can_disable_brs_ = to_bool(get_param(hp, "can_disable_brs", "false"), false);
    socketcan_ignore_errors_ =
      to_bool(get_param(hp, "socketcan_ignore_errors", "false"), false);
    allow_start_without_feedback_ =
      to_bool(get_param(hp, "allow_start_without_feedback", "false"), false);
    max_lost_polls_ = to_int(get_param(hp, "max_lost_polls", "5"), 5);

    read_timeout_ms_ = to_double(get_param(hp, "read_timeout_ms", "50.0"), 50.0);
    poll_grace_ms_ = to_double(get_param(hp, "poll_grace_ms", "2.0"), 2.0);
    final_wait_ms_ = to_double(get_param(hp, "final_wait_ms", "0.05"), 0.05);
    stale_after_s_ =
      to_double(get_param(hp, "stale_after_s", "0.2"), 0.2);
    startup_query_attempts_ =
      std::max(1, to_int(get_param(hp, "startup_query_attempts", "5"), 5));
    startup_query_sleep_ms_ =
      to_double(get_param(hp, "startup_query_sleep_ms", "20.0"), 20.0);
    query_feedback_on_write_ =
      to_bool(get_param(hp, "query_feedback_on_write", "true"), true);
    kp_des_ = to_double(get_param(hp, "kp_des", "2600.0"), 2600.0);
    kd_des_ = to_double(get_param(hp, "kd_des", "30.0"), 30.0);
    kp_nominal_ = to_double(get_param(hp, "kp_nominal", "900.0"), 900.0);
    kd_nominal_ = to_double(get_param(hp, "kd_nominal", "9.0"), 9.0);
    max_torque_ = to_double(get_param(hp, "max_torque", "5.0"), 5.0);
    grav_k2_ = to_double(get_param(hp, "grav_k2", "0.0"), 0.0);
    grav_k3_ = to_double(get_param(hp, "grav_k3", "0.0"), 0.0);
    use_traj_limits_ = to_bool(get_param(hp, "use_traj_limits", "false"), false);
    velocity_limit_turns_s_ =
      to_double(get_param(hp, "velocity_limit_turns_s", "0.4"), 0.4);
    accel_limit_turns_s2_ =
      to_double(get_param(hp, "accel_limit_turns_s2", "0.4"), 0.4);
    guard_timeout_s_ =
      to_double(get_param(hp, "guard_timeout_s", "0.1"), 0.1);
    velocity_command_epsilon_ =
      std::max(0.0, to_double(get_param(hp, "velocity_command_epsilon", "1e-4"), 1e-4));
    gripper_enabled_ = to_bool(get_param(hp, "gripper_enabled", "true"), true);
    gripper_motor_id_ = to_int(get_param(hp, "gripper_motor_id", "7"), 7);
    gripper_command_topic_ =
      get_param(hp, "gripper_command_topic", "/arm6_gripper/command");
    gripper_joint_name_ = get_param(hp, "gripper_joint_name", "Joint7");
    gripper_direction_ = to_double(get_param(hp, "gripper_direction", "1.0"), 1.0);
    grip_kp_scale_ = to_double(get_param(hp, "grip_kp_scale", "1.0"), 1.0);
    grip_kd_scale_ = to_double(get_param(hp, "grip_kd_scale", "1.0"), 1.0);
    gripper_default_torque_ =
      to_double(get_param(hp, "gripper_default_torque", "0.1"), 0.1);
    grip_guard_timeout_s_ =
      to_double(get_param(hp, "grip_guard_timeout_s", "0.0"), 0.0);
    gripper_debug_ = to_bool(get_param(hp, "gripper_debug", "true"), true);

    if (kp_nominal_ <= 0.0 || kd_nominal_ <= 0.0) {
      RCLCPP_ERROR(
        logger_, "ERR parameter-invalid key=kp_nominal|kd_nominal value=%.3f|%.3f expected=positive",
        kp_nominal_, kd_nominal_);
      return hardware_interface::CallbackReturn::ERROR;
    }

    joints_.clear();
    joints_.reserve(info_.joints.size());
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
      const auto & ros_joint = info_.joints[i];
      if (!has_interface(ros_joint.command_interfaces, hardware_interface::HW_IF_POSITION) ||
        !has_interface(ros_joint.command_interfaces, hardware_interface::HW_IF_VELOCITY) ||
        !has_interface(ros_joint.state_interfaces, hardware_interface::HW_IF_POSITION) ||
        !has_interface(ros_joint.state_interfaces, hardware_interface::HW_IF_VELOCITY))
      {
        RCLCPP_ERROR(
          logger_,
          "ERR joint-invalid joint=%s expected=position+velocity_command_and_state",
          ros_joint.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }

      Joint joint;
      joint.name = ros_joint.name;
      joint.motor_id = to_int(
        get_param(ros_joint.parameters, "motor_id", std::to_string(i + 1)),
        static_cast<int>(i + 1));
      const double default_direction = (i == 0) ? -1.0 : 1.0;
      joint.direction = to_double(
        get_param(ros_joint.parameters, "direction", std::to_string(default_direction)),
        default_direction);
      joint.feedforward_torque = to_double(
        get_param(ros_joint.parameters, "feedforward_torque", "0.0"), 0.0);
      joint.state_position = initial_position_from_joint(ros_joint);
      joint.command_position = joint.state_position;
      joints_.push_back(std::move(joint));
    }

    query_format_.mode = mjbots::moteus::kInt8;
    query_format_.position = mjbots::moteus::kFloat;
    query_format_.velocity = mjbots::moteus::kFloat;
    query_format_.torque = mjbots::moteus::kIgnore;
    query_format_.fault = mjbots::moteus::kInt8;
    query_format_.voltage = mjbots::moteus::kIgnore;
    query_format_.temperature = mjbots::moteus::kIgnore;

    position_format_.position = mjbots::moteus::kFloat;
    position_format_.velocity = mjbots::moteus::kFloat;
    position_format_.feedforward_torque = mjbots::moteus::kFloat;
    position_format_.kp_scale = mjbots::moteus::kFloat;
    position_format_.kd_scale = mjbots::moteus::kFloat;
    position_format_.maximum_torque = mjbots::moteus::kFloat;
    if (std::isfinite(guard_timeout_s_) && guard_timeout_s_ > 0.0) {
      position_format_.watchdog_timeout = mjbots::moteus::kFloat;
    }
    if (use_traj_limits_) {
      position_format_.velocity_limit = mjbots::moteus::kFloat;
      position_format_.accel_limit = mjbots::moteus::kFloat;
    }

    gripper_position_format_.position = mjbots::moteus::kFloat;
    gripper_position_format_.velocity = mjbots::moteus::kFloat;
    gripper_position_format_.kp_scale = mjbots::moteus::kFloat;
    gripper_position_format_.kd_scale = mjbots::moteus::kFloat;
    gripper_position_format_.maximum_torque = mjbots::moteus::kFloat;
    if (std::isfinite(grip_guard_timeout_s_) && grip_guard_timeout_s_ > 0.0) {
      gripper_position_format_.watchdog_timeout = mjbots::moteus::kFloat;
    }

    return hardware_interface::CallbackReturn::SUCCESS;
  }


hardware_interface::CallbackReturn MoteusJointSystem::on_configure(
    const rclcpp_lifecycle::State &)
  {
#ifdef MJBOTS_MOTEUS_ENABLE_SOCKETCAN
    try {
      if (transport_type_ == "fdcanusb") {
        mjbots::moteus::Fdcanusb::Options options;
        options.disable_brs = can_disable_brs_;
        options.min_ok_wait_ns = 0;
        options.min_rcv_wait_ns = static_cast<uint32_t>(read_timeout_ms_ * 1e6);
        options.rx_extra_wait_ns = static_cast<uint32_t>(poll_grace_ms_ * 1e6);
        options.final_wait_ns = static_cast<uint32_t>(final_wait_ms_ * 1e6);
        options.max_pipeline = -1;
        transport_ = std::make_shared<mjbots::moteus::Fdcanusb>(fdcanusb_path_, options);
      } else if (transport_type_ == "socketcan") {
        CanFdTransport::Options options;
        options.ifname = can_interface_;
        options.disable_brs = can_disable_brs_;
        options.ignore_errors = socketcan_ignore_errors_;
        options.min_ok_wait_ns = 0;
        options.min_rcv_wait_ns = static_cast<uint32_t>(read_timeout_ms_ * 1e6);
        options.poll_grace_ns = static_cast<uint32_t>(poll_grace_ms_ * 1e6);
        options.final_wait_ns = static_cast<uint32_t>(final_wait_ms_ * 1e6);
        options.max_pipeline = -1;
        transport_ = std::make_shared<CanFdTransport>(options);
      } else {
        RCLCPP_ERROR(
          logger_,
          "ERR transport-unsupported transport=%s allowed=socketcan|fdcanusb",
          transport_type_.c_str());
        cleanup_resources();
        return hardware_interface::CallbackReturn::ERROR;
      }

      controllers_.clear();
      for (const auto & joint : joints_) {
        mjbots::moteus::Controller::Options controller_options;
        controller_options.id = joint.motor_id;
        controller_options.transport = transport_;
        controller_options.default_query = false;
        controller_options.query_format = query_format_;
        controller_options.position_format = position_format_;
        controllers_.emplace(
          joint.motor_id,
          std::make_shared<mjbots::moteus::Controller>(controller_options));
      }

      if (gripper_enabled_) {
        mjbots::moteus::Controller::Options gripper_options;
        gripper_options.id = gripper_motor_id_;
        gripper_options.transport = transport_;
        gripper_options.default_query = false;
        gripper_options.position_format = gripper_position_format_;
        gripper_controller_ = std::make_shared<mjbots::moteus::Controller>(gripper_options);
        start_gripper_subscription();
      }

      send_stop_commands("startup fault clear");
      std::this_thread::sleep_for(std::chrono::milliseconds(50));

      const FeedbackSummary feedback = acquire_startup_feedback();

      if (feedback.updated != joints_.size() && !allow_start_without_feedback_) {
        RCLCPP_ERROR(
          logger_,
          "ERR startup-abort reason=feedback_open got=%zu want=%zu transport=%s "
          "seen=[%s] missing=[%s]",
          feedback.updated, joints_.size(), transport_label().c_str(),
          join_ids(feedback.seen).c_str(), join_ids(feedback.missing).c_str());
        cleanup_resources();
        return hardware_interface::CallbackReturn::ERROR;
      }

      for (auto & joint : joints_) {
        joint.command_position = joint.state_position;
        joint.command_velocity = 0.0;
      }

      RCLCPP_INFO(
        logger_,
        "INFO configured transport=%s label=%s joints=%zu kp_scale=%.3f kd_scale=%.3f "
        "read_timeout_ms=%.1f feedback_on_write=%s",
        transport_type_.c_str(), transport_label().c_str(), joints_.size(),
        kp_des_ / kp_nominal_,
        kd_des_ / kd_nominal_,
        read_timeout_ms_,
        query_feedback_on_write_ ? "true" : "false");
      if (gripper_enabled_) {
        RCLCPP_INFO(
          logger_,
          "INFO gripper-subscriber topic=%s joint=%s motor_id=%d torque_default=%.3f",
          gripper_command_topic_.c_str(), gripper_joint_name_.c_str(),
          gripper_motor_id_, gripper_default_torque_);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger_, "ERR configure-failed error=%s", e.what());
      cleanup_resources();
      return hardware_interface::CallbackReturn::ERROR;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
#else
    RCLCPP_ERROR(logger_, "ERR transport-unavailable reason=socketcan_disabled_at_build");
    return hardware_interface::CallbackReturn::ERROR;
#endif
  }


hardware_interface::CallbackReturn MoteusJointSystem::on_activate(
    const rclcpp_lifecycle::State &)
  {
    active_ = false;
    send_stop_commands("activation fault clear");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    for (auto & joint : joints_) {
      joint.command_position = joint.state_position;
      joint.command_velocity = 0.0;
    }
    if (!send_hold_current_commands()) {
      active_ = false;
      return hardware_interface::CallbackReturn::ERROR;
    }
    active_ = true;
    return hardware_interface::CallbackReturn::SUCCESS;
  }


hardware_interface::CallbackReturn MoteusJointSystem::on_deactivate(
    const rclcpp_lifecycle::State &)
  {
    active_ = false;
    send_stop_commands("deactivate");
    return hardware_interface::CallbackReturn::SUCCESS;
  }


void MoteusJointSystem::cleanup_resources()
  {
    active_ = false;
    feedback_initialized_ = false;
    lost_polls_ = 0;
    stop_gripper_subscription();
    gripper_controller_.reset();
    controllers_.clear();
    transport_.reset();
  }


hardware_interface::CallbackReturn MoteusJointSystem::on_cleanup(
    const rclcpp_lifecycle::State &)
  {
    cleanup_resources();
    return hardware_interface::CallbackReturn::SUCCESS;
  }


std::vector<hardware_interface::StateInterface> MoteusJointSystem::export_state_interfaces()
  {
    std::vector<hardware_interface::StateInterface> interfaces;
    for (auto & joint : joints_) {
      interfaces.emplace_back(
        joint.name, hardware_interface::HW_IF_POSITION, &joint.state_position);
      interfaces.emplace_back(
        joint.name, hardware_interface::HW_IF_VELOCITY, &joint.state_velocity);
    }
    return interfaces;
  }


std::vector<hardware_interface::CommandInterface> MoteusJointSystem::export_command_interfaces()
  {
    std::vector<hardware_interface::CommandInterface> interfaces;
    for (auto & joint : joints_) {
      interfaces.emplace_back(
        joint.name, hardware_interface::HW_IF_POSITION, &joint.command_position);
      interfaces.emplace_back(
        joint.name, hardware_interface::HW_IF_VELOCITY, &joint.command_velocity);
    }
    return interfaces;
  }

}  // namespace arm6_hw

PLUGINLIB_EXPORT_CLASS(
  arm6_hw::MoteusJointSystem, hardware_interface::SystemInterface)
