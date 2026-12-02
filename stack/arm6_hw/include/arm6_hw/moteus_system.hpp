// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// The ros2_control SystemInterface for a stack of Moteus joint controllers.
//
// This header is the shape of the object, not the behaviour: every method is
// defined in one of the five translation units next to it, grouped by what the
// method decides (see docs/layers.md):
//
//   lifecycle  when the plugin is allowed to touch hardware
//   startup    whether the feedback loop is closed enough to start
//   feedback   what came back from the bus
//   command    what goes onto the bus
//   gripper    the second, optional controller on the same bus

#ifndef ARM6_HW__MOTEUS_SYSTEM_HPP_
#define ARM6_HW__MOTEUS_SYSTEM_HPP_

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "moteus.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "arm6_hw/canfd_transport.hpp"

namespace arm6_hw
{

class MoteusJointSystem : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & hardware_info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State &) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State &) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State &) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State &) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time &, const rclcpp::Duration &) override;

  hardware_interface::return_type write(
    const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  struct Joint
  {
    std::string name;
    int motor_id = 0;
    double direction = 1.0;
    double feedforward_torque = 0.0;
    double state_position = 0.0;
    double state_velocity = 0.0;
    double state_effort = 0.0;
    double command_position = 0.0;
    double command_velocity = 0.0;
    bool feedback_seen = false;
    std::chrono::steady_clock::time_point last_feedback_time{};
  };

  struct FeedbackSummary
  {
    std::size_t updated{0};
    std::vector<int> seen;
    std::vector<int> missing;
  };

  struct GripperCommand
  {
    double position = 0.0;
    double torque = 0.1;
  };

  void start_gripper_subscription();

  void stop_gripper_subscription();

  void cleanup_resources();

  void handle_gripper_message(const sensor_msgs::msg::JointState & msg);

  bool consume_pending_gripper_command();

  bool send_gripper_command();

  static std::string join_ids(const std::vector<int> & ids);

  bool feedback_is_stale() const;

  std::vector<int> stale_joint_ids(std::chrono::steady_clock::time_point now) const;

  FeedbackSummary parse_and_update_replies(
    const std::vector<mjbots::moteus::CanFdFrame> & replies);

  FeedbackSummary query_and_update_state();

  /// Poll the joints until every one has answered, up to
  /// startup_query_attempts_ times, and report what was seen and what was
  /// not. Returning the summary rather than throwing keeps the decision
  /// about starting with an open feedback loop in on_configure.
  FeedbackSummary acquire_startup_feedback();

  hardware_interface::return_type handle_feedback_result(
    const FeedbackSummary & feedback,
    const char * phase);

  bool send_position_commands(bool hold_current = false);

  bool send_hold_current_commands();

  void send_stop_commands(const char * phase);

  std::string transport_label() const;

  rclcpp::Logger logger_{rclcpp::get_logger("arm6_hw")};
  std::vector<Joint> joints_;
  std::unordered_map<int, std::shared_ptr<mjbots::moteus::Controller>> controllers_;
  std::shared_ptr<mjbots::moteus::Transport> transport_;
  std::shared_ptr<mjbots::moteus::Controller> gripper_controller_;
  mjbots::moteus::Query::Format query_format_;
  mjbots::moteus::PositionMode::Format position_format_;
  mjbots::moteus::PositionMode::Format gripper_position_format_;

  std::string transport_type_{"socketcan"};
  std::string can_interface_{"can0"};
  std::string fdcanusb_path_;
  bool can_disable_brs_{false};
  bool socketcan_ignore_errors_{false};
  bool allow_start_without_feedback_{false};
  bool active_{false};
  bool use_traj_limits_{false};
  bool query_feedback_on_write_{true};
  bool feedback_initialized_{false};
  int max_lost_polls_{5};
  int lost_polls_{0};
  int startup_query_attempts_{5};

  std::chrono::steady_clock::time_point last_feedback_time_{};

  double read_timeout_ms_{50.0};
  double poll_grace_ms_{2.0};
  double final_wait_ms_{0.05};
  double stale_after_s_{0.2};
  double startup_query_sleep_ms_{20.0};
  double kp_des_{2600.0};
  double kd_des_{30.0};
  double kp_nominal_{900.0};
  double kd_nominal_{9.0};
  double max_torque_{5.0};
  double grav_k2_{0.0};
  double grav_k3_{0.0};
  double velocity_limit_turns_s_{0.4};
  double accel_limit_turns_s2_{0.4};
  double guard_timeout_s_{0.1};
  double velocity_command_epsilon_{1e-4};

  bool gripper_enabled_{true};
  bool gripper_debug_{true};
  int gripper_motor_id_{7};
  std::string gripper_command_topic_{"/arm6_gripper/command"};
  std::string gripper_joint_name_{"Joint7"};
  double gripper_direction_{1.0};
  double grip_kp_scale_{1.0};
  double grip_kd_scale_{1.0};
  double gripper_default_torque_{0.1};
  double grip_guard_timeout_s_{0.0};
  std::mutex gripper_mutex_;
  GripperCommand pending_gripper_command_;
  GripperCommand gripper_command_to_send_;
  bool pending_gripper_command_valid_{false};
  std::shared_ptr<rclcpp::Node> gripper_node_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gripper_sub_;
  std::thread gripper_spin_thread_;
  std::atomic<bool> gripper_spin_running_{true};
};

}  // namespace arm6_hw

#endif  // ARM6_HW__MOTEUS_SYSTEM_HPP_
