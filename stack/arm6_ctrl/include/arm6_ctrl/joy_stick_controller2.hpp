// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// The Cartesian servo node: one declaration, and the definitions live in the
// units that own them.
//
//   src/teleop/joy_stick_controller2.cpp   construction and main()
//   src/teleop/joy_servo_run.cpp           the control loop
//   src/teleop/joy_servo_output.cpp        the six publishers behind it
//
// The class was 900 lines in a single translation unit with the settings and
// the maths inline above it. Nothing was rewritten to split it: the bodies are
// the ones that were there, and what changed is the qualification.
#ifndef ARM6_CTRL__JOY_STICK_CONTROLLER2_HPP_
#define ARM6_CTRL__JOY_STICK_CONTROLLER2_HPP_

#include <Eigen/Dense>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <array>
#include <atomic>
#include <mutex>
#include <string>

#include "arm6_ctrl/joy_servo.hpp"

namespace arm6_ctrl
{

class JoyStickController2 : public rclcpp::Node
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

  JoyStickController2();

  /// The control loop. Returns when Start is pressed or the context shuts down.
  void run();

private:
  void resetMotionStateFromFeedback(bool clear_input);
  void publishHoldTrajectory(double hold_time);
  void publishVelocityCommand(const std::array<double, 6> & qd);
  void publishZeroVelocity();
  void publishTrajectoryCommand(const trajectory_msgs::msg::JointTrajectory & trajectory);
  void publishGripperCommand(double position, const char * action);

  static constexpr std::array<double, 6> SPEED_SCALES = {0.25, 0.5, 1.0, 1.5, 2.0, 3.0};

  std::atomic<int> speed_idx_;
  double speed_scale_cmd_;
  std::atomic<bool> mode_translation_;
  std::atomic<bool> has_joy_;
  std::atomic<bool> has_joints_;
  std::atomic<bool> jog_active_;
  std::atomic<bool> was_moving_;

  double linear_step_;
  double angular_step_;
  double control_rate_;
  double linear_speed_;
  double angular_speed_;
  double smooth_alpha_;
  double input_slew_;
  double input_curve_;
  double dls_lambda_;
  double cartesian_kp_;
  double orientation_kp_;
  double max_joint_vel_;
  double max_joint_acc_;
  double follow_err_limit_;
  double speed_tau_;
  double stop_decel_time_;
  double stop_final_vel_;
  double trajectory_time_;
  double trajectory_horizon_;
  double publish_period_;
  int trajectory_points_;
  bool publish_velocity_;
  bool warned_action_unready_ = false;
  std::atomic<bool> pending_goal_active_{false};
  int axis_x_;
  int axis_y_;
  int axis_z_;
  int axis_z_alt_;
  int axis_yaw_;
  double sign_x_;
  double sign_y_;
  double sign_z_;
  bool joy_debug_;
  bool gripper_debug_;
  double vel_scaling_;
  double acc_scaling_;
  double gripper_open_pos_;
  double gripper_close_pos_;
  double gripper_torque_;
  bool move_to_initial_pose_;
  std::string command_mode_;
  std::string action_name_;
  std::string velocity_command_topic_;
  std::string end_effector_link_;
  double tcp_offset_y_;

  std::mutex joy_mutex_;
  sensor_msgs::msg::Joy joy_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

  std::mutex joint_mutex_;
  std::array<double, 6> current_q_;
  std::array<double, 6> command_q_;
  std::array<double, 6> command_qd_;
  std::array<double, 6> last_target_q_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_pub_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr trajectory_action_client_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gripper_pub_;
  Eigen::VectorXd smoothed_cmd_;
};

}  // namespace arm6_ctrl

#endif  // ARM6_CTRL__JOY_STICK_CONTROLLER2_HPP_
