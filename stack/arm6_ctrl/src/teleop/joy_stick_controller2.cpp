// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// Construction only: parameter defaults and the two incoming topics. The
// control loop is in joy_servo_run.cpp and the outgoing side in
// joy_servo_output.cpp.

#include "arm6_ctrl/joy_stick_controller2.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace arm6_ctrl
{

JoyStickController2::JoyStickController2()
: Node("arm6_joy_servo_node"),
  speed_idx_(2),
  speed_scale_cmd_(1.0),
  mode_translation_(true),
  has_joy_(false),
  has_joints_(false),
  jog_active_(true),
  was_moving_(false)
{

  declare_parameter("linear_step", DEF_LINEAR_STEP);
  declare_parameter("angular_step", DEF_ANGULAR_STEP);
  declare_parameter("control_rate", DEF_CONTROL_RATE);
  declare_parameter("smooth_alpha", DEF_SMOOTH_ALPHA);
  declare_parameter("input_slew", DEF_INPUT_SLEW);
  declare_parameter("input_curve", DEF_INPUT_CURVE);
  declare_parameter("dls_lambda", DEF_DLS_LAMBDA);
  declare_parameter("cartesian_kp", DEF_CART_KP);
  declare_parameter("orientation_kp", DEF_ORIENT_KP);
  declare_parameter("max_joint_vel", DEF_MAX_JOINT_VEL);
  declare_parameter("max_joint_acc", DEF_MAX_JOINT_ACC);
  declare_parameter("follow_error_limit", DEF_FOLLOW_ERR);
  declare_parameter("speed_tau", DEF_SPEED_TAU);
  declare_parameter("trajectory_time", DEF_TRAJECTORY_TIME);
  declare_parameter("trajectory_horizon", DEF_TRAJECTORY_HORIZON);
  declare_parameter("trajectory_points", DEF_TRAJECTORY_POINTS);
  declare_parameter("publish_period", DEF_PUBLISH_PERIOD);
  declare_parameter("publish_velocity", true);
  declare_parameter("command_mode", std::string("topic"));
  declare_parameter("action_name", std::string("/arm6_controller/follow_joint_trajectory"));
  declare_parameter(
      "velocity_command_topic",
      std::string("/arm6_velocity_controller/commands"));
  declare_parameter("tcp_offset_y", DEFAULT_TCP_OFFSET_Y);
  declare_parameter("axis_x", 0);
  declare_parameter("axis_y", 1);
  declare_parameter("axis_z", 4);
  declare_parameter("axis_z_alt", 3);
  declare_parameter("axis_yaw", 3);
  declare_parameter("sign_x", 1.0);
  declare_parameter("sign_y", 1.0);
  declare_parameter("sign_z", 1.0);
  declare_parameter("joy_debug", false);
  declare_parameter("gripper_debug", true);
  declare_parameter("vel_scaling", 0.5);
  declare_parameter("acc_scaling", 0.5);
  declare_parameter("end_effector_link", DEFAULT_EE_LINK);
  declare_parameter("move_to_initial_pose", false);
  declare_parameter("gripper_open_position", 0.0);
  declare_parameter("gripper_close_position", -2.0);
  declare_parameter("gripper_torque", 0.1);

  linear_step_ = get_parameter("linear_step").as_double();
  angular_step_ = get_parameter("angular_step").as_double();
  control_rate_ = std::max(20.0, get_parameter("control_rate").as_double());
  smooth_alpha_ = std::clamp(get_parameter("smooth_alpha").as_double(), 0.0, 1.0);
  input_slew_ = std::max(0.1, get_parameter("input_slew").as_double());
  input_curve_ = std::clamp(get_parameter("input_curve").as_double(), 0.0, 1.0);
  dls_lambda_ = std::max(1e-4, get_parameter("dls_lambda").as_double());
  cartesian_kp_ = std::max(0.0, get_parameter("cartesian_kp").as_double());
  orientation_kp_ = std::max(0.0, get_parameter("orientation_kp").as_double());
  max_joint_vel_ = std::max(0.02, get_parameter("max_joint_vel").as_double());
  max_joint_acc_ = std::max(0.05, get_parameter("max_joint_acc").as_double());
  follow_err_limit_ = std::max(0.02, get_parameter("follow_error_limit").as_double());
  speed_tau_ = std::max(0.0, get_parameter("speed_tau").as_double());
  trajectory_time_ = std::clamp(get_parameter("trajectory_time").as_double(), 0.005, 0.05);
  trajectory_horizon_ = std::clamp(get_parameter("trajectory_horizon").as_double(), 0.05, 0.30);
  trajectory_points_ = std::clamp(static_cast<int>(get_parameter("trajectory_points").as_int()), 2, 20);
  publish_period_ = std::clamp(get_parameter("publish_period").as_double(), 0.01, 0.10);
  publish_velocity_ = get_parameter("publish_velocity").as_bool();
  command_mode_ = get_parameter("command_mode").as_string();
  action_name_ = get_parameter("action_name").as_string();
  velocity_command_topic_ = get_parameter("velocity_command_topic").as_string();
  tcp_offset_y_ = get_parameter("tcp_offset_y").as_double();
  axis_x_ = get_parameter("axis_x").as_int();
  axis_y_ = get_parameter("axis_y").as_int();
  axis_z_ = get_parameter("axis_z").as_int();
  axis_z_alt_ = get_parameter("axis_z_alt").as_int();
  axis_yaw_ = get_parameter("axis_yaw").as_int();
  sign_x_ = get_parameter("sign_x").as_double() >= 0.0 ? 1.0 : -1.0;
  sign_y_ = get_parameter("sign_y").as_double() >= 0.0 ? 1.0 : -1.0;
  sign_z_ = get_parameter("sign_z").as_double() >= 0.0 ? 1.0 : -1.0;
  joy_debug_ = get_parameter("joy_debug").as_bool();
  gripper_debug_ = get_parameter("gripper_debug").as_bool();
  vel_scaling_ = get_parameter("vel_scaling").as_double();
  acc_scaling_ = get_parameter("acc_scaling").as_double();
  end_effector_link_ = get_parameter("end_effector_link").as_string();
  move_to_initial_pose_ = get_parameter("move_to_initial_pose").as_bool();
  gripper_open_pos_ = get_parameter("gripper_open_position").as_double();
  gripper_close_pos_ = get_parameter("gripper_close_position").as_double();
  gripper_torque_ = get_parameter("gripper_torque").as_double();

  linear_speed_ = linear_step_ * control_rate_;
  angular_speed_ = angular_step_ * control_rate_;
  speed_scale_cmd_ = SPEED_SCALES[speed_idx_];

  declare_parameter(
      "robot_description_kinematics.arm6.kinematics_solver",
      std::string("kdl_kinematics_plugin/KDLKinematicsPlugin"));
  declare_parameter(
      "robot_description_kinematics.arm6.kinematics_solver_search_resolution",
      0.5);
  declare_parameter(
      "robot_description_kinematics.arm6.kinematics_solver_timeout",
      0.05);

  joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      "/joy", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Joy::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(joy_mutex_);
          joy_ = *msg;
          has_joy_ = true;
      });

  joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(joint_mutex_);
          for (size_t i = 0; i < msg->name.size(); ++i) {
              for (size_t j = 0; j < JOINT_NAMES.size(); ++j) {
                  if (msg->name[i] == JOINT_NAMES[j] && i < msg->position.size()) {
                      current_q_[j] = msg->position[i];
                  }
              }
          }
          has_joints_ = true;
      });

  trajectory_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/arm6_controller/joint_trajectory", 1);
  velocity_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      velocity_command_topic_, 1);
  gripper_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      "/arm6_gripper/command", 1);

  smoothed_cmd_ = Eigen::VectorXd::Zero(6);
  current_q_.fill(0.0);
  command_q_.fill(0.0);
  command_qd_.fill(0.0);
  last_target_q_.fill(0.0);

  RCLCPP_INFO(
      get_logger(),
      "joy_stick_controller2: ee=%s rate=%.0fHz linear=%.1fmm/cycle angular=%.2fdeg/cycle",
      end_effector_link_.c_str(),
      control_rate_,
      linear_step_ * 1000.0,
      angular_step_ * 180.0 / M_PI);
  RCLCPP_INFO(
      get_logger(),
      "servo: speed=%.3fm/s angular=%.2frad/s kp=%.1f lambda=%.3f max_qd=%.2f max_qdd=%.2f",
      linear_speed_,
      angular_speed_,
      cartesian_kp_,
      dls_lambda_,
      max_joint_vel_,
      max_joint_acc_);
  RCLCPP_INFO(
      get_logger(),
      "orientation lock kp=%.1f",
      orientation_kp_);
  RCLCPP_INFO(
      get_logger(),
      "tcp offset y=%.5f m",
      tcp_offset_y_);
  RCLCPP_INFO(
      get_logger(),
      "stop behavior: immediate zero-velocity brake + current-pose hold");
  RCLCPP_INFO(
      get_logger(),
      "trajectory output: time=%.3fs publish_velocity=%s",
      trajectory_time_,
      publish_velocity_ ? "true" : "false");
  RCLCPP_INFO(
      get_logger(),
      "trajectory horizon: %.3fs points=%d publish_period=%.3fs",
      trajectory_horizon_,
      trajectory_points_,
      publish_period_);
  RCLCPP_INFO(
      get_logger(),
      "command output: mode=%s action=%s",
      command_mode_.c_str(),
      action_name_.c_str());
  RCLCPP_INFO(
      get_logger(),
      "servo velocity output: %s",
      velocity_command_topic_.c_str());
  if (command_mode_ == "action") {
      RCLCPP_WARN(
          get_logger(),
          "command_mode=action will feel stepped; use topic mode for smoother streaming motion.");
  }
  RCLCPP_INFO(
      get_logger(),
      "joy axes: x=%d y=%d z=%d alt_z=%d yaw=%d signs=(%.0f,%.0f,%.0f)",
      axis_x_,
      axis_y_,
      axis_z_,
      axis_z_alt_,
      axis_yaw_,
      sign_x_,
      sign_y_,
      sign_z_);
  RCLCPP_INFO(
      get_logger(),
      "gripper: topic=/arm6_gripper/command L3(btn%d)=open %.3frad R3(btn%d)=close %.3frad torque=%.3f debug=%s",
      BTN_L3,
      gripper_open_pos_,
      BTN_R3,
      gripper_close_pos_,
      gripper_torque_,
      gripper_debug_ ? "true" : "false");
}

}  // namespace arm6_ctrl

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<arm6_ctrl::JoyStickController2>();
  node->run();
  rclcpp::shutdown();
  return 0;
}
