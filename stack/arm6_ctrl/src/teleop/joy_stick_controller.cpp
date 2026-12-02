// SPDX-License-Identifier: MIT

/**
 * joy_stick_controller.cpp - Xbox controller teleoperation for arm end-effector (link6_1)
 *
 * Core path: bypasses MoveIt planning; Jacobian IK (~0.1 ms) + direct trajectory publish
 *
 * Architecture:
 *   [joy_node] -> /joy -> [this node] -> /arm6_controller/joint_trajectory
 *                           ^ /joint_states (feedback)
 *
 * Xbox mapping (Cartesian end-effector control):
 *   Left stick X/Y -> XY translation     Right stick Y -> Z translation
 *   Right stick X  -> Yaw rotation       LT/RT -> Roll rotation
 *   LB/RB          -> Pitch rotation     D-pad -> fine adjustment
 *   A=toggle mode  B=stop & home  X=initial pose  L3/R3=gripper open/close  Start=exit
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>
#include <atomic>
#include <thread>
#include <chrono>
#include <vector>
#include <string>

// ======================= Constants ======================================
static constexpr double DEADZONE         = 0.10;
static constexpr double DEF_LIN_STEP     = 0.001;  // m/step (1 mm)
static constexpr double DEF_ANG_STEP     = 0.016;  // rad/step (~0.9 deg)
static constexpr double DEF_SMOOTH_ALPHA = 0.22;
static constexpr double DEF_CTRL_RATE    = 50.0;   // Hz
static constexpr double DLS_LAMBDA       = 0.01;   // DLS damping factor
static constexpr double DEF_MAX_JNT_VEL  = 0.4;    // rad/s max joint velocity
static constexpr double DEF_MAX_JNT_ACC  = 1.2;    // rad/s^2 max joint acceleration
static constexpr double DEF_INPUT_SLEW   = 4.0;    // normalized input/s slew rate
static constexpr double DEF_INPUT_CURVE  = 0.35;   // 0=linear, 1=cubic
static constexpr double DEF_SPEED_TAU    = 0.18;   // s speed scale time constant
static constexpr double DEF_FOLLOW_ERR   = 0.25;   // rad max cmd/feedback deviation
static constexpr double STOP_CMD_EPS     = 0.012;  // normalized command deadband
static constexpr double STOP_QDOT_EPS    = 0.008;  // rad/s

// Workspace bounds (Cartesian, meters)
static constexpr double WS_X_MIN = -0.25, WS_X_MAX = 0.25;
static constexpr double WS_Y_MIN =  0.05, WS_Y_MAX = 0.35;
static constexpr double WS_Z_MIN =  0.01, WS_Z_MAX = 0.40;
static constexpr double WS_R_MIN =  0.08, WS_R_MAX = 0.35;
static constexpr double STOP_HOLD_TIME = 0.08;  // s
static constexpr int BTN_L3 = 9;
static constexpr int BTN_R3 = 10;

static const std::vector<std::string> JOINT_NAMES =
    {"Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"};
static const std::string GRIPPER_JOINT_NAME = "Joint7";

// ======================= Utility helpers ================================
static double applyDeadzone(double v, double dz) {
    if (std::fabs(v) < dz) return 0.0;
    double s = (v > 0) ? 1.0 : -1.0;
    return s * (std::fabs(v) - dz) / (1.0 - dz);
}

static double shapeCommand(double v, double curve) {
    v = std::clamp(v, -1.0, 1.0);
    curve = std::clamp(curve, 0.0, 1.0);
    return (1.0 - curve) * v + curve * v * v * v;
}

static double moveToward(double current, double target, double max_delta) {
    if (max_delta <= 0.0) return target;
    if (target > current + max_delta) return current + max_delta;
    if (target < current - max_delta) return current - max_delta;
    return target;
}

static double maxAbs(const std::array<double, 6>& values) {
    double m = 0.0;
    for (double v : values) m = std::max(m, std::fabs(v));
    return m;
}

static bool clampWorkspace(Eigen::Vector3d& p) {
    bool c = false;
    auto cl = [&](double& v, double lo, double hi) {
        if (v < lo) { v = lo; c = true; } if (v > hi) { v = hi; c = true; }
    };
    cl(p.x(), WS_X_MIN, WS_X_MAX);
    cl(p.y(), WS_Y_MIN, WS_Y_MAX);
    cl(p.z(), WS_Z_MIN, WS_Z_MAX);
    double r = p.norm();
    if (r > 1e-6 && r < WS_R_MIN) { p *= WS_R_MIN / r; c = true; }
    if (r > WS_R_MAX) { p *= WS_R_MAX / r; c = true; }
    return c;
}

// ======================= Controller =====================================
class JoyStickController : public rclcpp::Node {
public:
    JoyStickController() : Node("arm6_joy_teleop_node"),
        speed_idx_(2), speed_scale_cmd_(1.0),
        mode_trans_(true), has_joy_(false), has_joints_(false),
        jog_active_(true), was_moving_(false)
    {
        declare_parameter("linear_step",   DEF_LIN_STEP);
        declare_parameter("angular_step",  DEF_ANG_STEP);
        declare_parameter("max_joint_vel", DEF_MAX_JNT_VEL);
        declare_parameter("max_joint_acc", DEF_MAX_JNT_ACC);
        declare_parameter("smooth_alpha",  DEF_SMOOTH_ALPHA);
        declare_parameter("input_slew",    DEF_INPUT_SLEW);
        declare_parameter("input_curve",   DEF_INPUT_CURVE);
        declare_parameter("speed_tau",     DEF_SPEED_TAU);
        declare_parameter("follow_error_limit", DEF_FOLLOW_ERR);
        declare_parameter("control_rate",  DEF_CTRL_RATE);
        declare_parameter("vel_scaling",   0.5);
        declare_parameter("acc_scaling",   0.5);
        declare_parameter("position",      1.0);
        declare_parameter("torque",        0.1);
        const double gripper_position_default = get_parameter("position").as_double();
        const double gripper_torque_default = get_parameter("torque").as_double();
        declare_parameter("gripper_open_position",  0.0);
        declare_parameter("gripper_close_position", gripper_position_default);
        declare_parameter("gripper_torque",         gripper_torque_default);
        lin_step_   = get_parameter("linear_step").as_double();
        ang_step_   = get_parameter("angular_step").as_double();
        max_jnt_vel_= std::max(0.02, get_parameter("max_joint_vel").as_double());
        max_jnt_acc_= std::max(0.05, get_parameter("max_joint_acc").as_double());
        alpha_      = std::clamp(get_parameter("smooth_alpha").as_double(), 0.0, 1.0);
        input_slew_ = std::max(0.1, get_parameter("input_slew").as_double());
        input_curve_= std::clamp(get_parameter("input_curve").as_double(), 0.0, 1.0);
        speed_tau_  = std::max(0.0, get_parameter("speed_tau").as_double());
        follow_err_limit_ = std::max(0.02, get_parameter("follow_error_limit").as_double());
        ctrl_rate_  = std::max(10.0, get_parameter("control_rate").as_double());
        vel_sc_     = get_parameter("vel_scaling").as_double();
        acc_sc_     = get_parameter("acc_scaling").as_double();
        gripper_open_pos_  = get_parameter("gripper_open_position").as_double();
        gripper_close_pos_ = get_parameter("gripper_close_position").as_double();
        gripper_torque_    = get_parameter("gripper_torque").as_double();
        lin_speed_  = lin_step_ * ctrl_rate_;
        ang_speed_  = ang_step_ * ctrl_rate_;
        speed_scale_cmd_ = SPEED_SCALES[speed_idx_];

        declare_parameter("robot_description_kinematics.arm6.kinematics_solver",
            std::string("kdl_kinematics_plugin/KDLKinematicsPlugin"));
        declare_parameter("robot_description_kinematics.arm6.kinematics_solver_search_resolution", 0.5);
        declare_parameter("robot_description_kinematics.arm6.kinematics_solver_timeout", 0.05);

        joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
            "/joy", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Joy::SharedPtr m) {
                std::lock_guard<std::mutex> lk(joy_mu_);
                joy_ = *m; has_joy_ = true;
            });
        js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::JointState::SharedPtr m) {
                std::lock_guard<std::mutex> lk(js_mu_);
                for (size_t i = 0; i < m->name.size(); ++i)
                    for (size_t j = 0; j < 6; ++j)
                        if (m->name[i] == JOINT_NAMES[j] && i < m->position.size())
                            cur_q_[j] = m->position[i];
                has_joints_ = true;
            });

        traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/arm6_controller/joint_trajectory", 1);
        gripper_pub_ = create_publisher<sensor_msgs::msg::JointState>(
            "/arm6_gripper/command", 1);

        sv_ = Eigen::VectorXd::Zero(6);
        std::fill(cur_q_.begin(), cur_q_.end(), 0.0);
        q_cmd_.fill(0.0);
        qd_cmd_.fill(0.0);
        last_q_target_.fill(0.0);
        has_last_target_ = false;

        RCLCPP_INFO(get_logger(),
            "Params: lin_step=%.1fmm ang_step=%.1f deg rate=%.0fHz max_vel=%.2frad/s max_acc=%.2frad/s^2",
            lin_step_*1000, ang_step_*180/M_PI, ctrl_rate_, max_jnt_vel_, max_jnt_acc_);
        RCLCPP_INFO(get_logger(),
            "  -> speed=%.3fm/s ang=%.2frad/s alpha=%.2f slew=%.1f/s curve=%.2f",
            lin_speed_, ang_speed_, alpha_, input_slew_, input_curve_);
        RCLCPP_INFO(get_logger(),
            "Gripper: L3_open=%.3frad R3_close=%.3frad torque=%.3fNm",
            gripper_open_pos_, gripper_close_pos_, gripper_torque_);
    }

    void run()
    {
        auto log = get_logger();

        // --- Initialize MoveIt and move to initial pose -----------------
        RCLCPP_INFO(log, "Initializing MoveIt...");
        auto mg = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
            shared_from_this(), "arm6");
        mg->setPlanningTime(5.0);
        mg->setMaxVelocityScalingFactor(vel_sc_);
        mg->setMaxAccelerationScalingFactor(acc_sc_);
        mg->setEndEffectorLink("link6_1");

        // Initial pose: end-effector pointing straight down
        geometry_msgs::msg::Pose init_pose;
        init_pose.position.x = 0.0;
        init_pose.position.y = 0.22;
        init_pose.position.z = 0.21;
        tf2::Quaternion q; q.setRPY(-M_PI_2, 0, 0); q.normalize();
        init_pose.orientation = tf2::toMsg(q);

        RCLCPP_INFO(log, "Moving to initial downward pose...");
        mg->setPoseTarget(init_pose);
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        if (mg->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
            RCLCPP_ERROR(log, "Planning failed!"); return;
        }
        mg->execute(plan);
        RCLCPP_INFO(log, "Reached initial pose");

        auto model = mg->getRobotModel();
        auto jmg   = model->getJointModelGroup("arm6");
        auto* link  = model->getLinkModel("link6_1");

        while (rclcpp::ok() && !has_joints_) {
            rclcpp::spin_some(shared_from_this());
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        {
            std::lock_guard<std::mutex> lk(js_mu_);
            q_cmd_ = cur_q_;
            qd_cmd_.fill(0.0);
            last_q_target_ = cur_q_;
            has_last_target_ = true;
        }
        auto state = std::make_shared<moveit::core::RobotState>(model);

        // --- Background spin thread -------------------------------------
        std::atomic<bool> spin_ok{true};
        std::thread spin_th([this, &spin_ok]() {
            while (spin_ok && rclcpp::ok()) {
                rclcpp::spin_some(shared_from_this());
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        });

        RCLCPP_INFO(log, "============================================");
        RCLCPP_INFO(log, "  Xbox Cartesian teleop ready!");
        RCLCPP_INFO(log, "  Left stick=XY  Right stick Y=Z  X=Yaw");
        RCLCPP_INFO(log, "  LT/RT=Roll  LB/RB=Pitch  D-pad=fine");
        RCLCPP_INFO(log, "  A=mode  Y=speed+  Back=speed-");
        RCLCPP_INFO(log, "  B=stop+home  X=init  L3=open  R3=close  Start=exit");
        RCLCPP_INFO(log, "  Speed levels: 25%% 50%% [100%%] 150%% 200%% 300%%");
        RCLCPP_INFO(log, "============================================");

        // --- Main control loop ------------------------------------------
        auto t_prev = std::chrono::steady_clock::now();
        auto next_tick = t_prev;
        const auto ctrl_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / ctrl_rate_));
        auto wait_next_tick = [&]() {
            next_tick += ctrl_period;
            const auto t_after = std::chrono::steady_clock::now();
            if (next_tick > t_after) {
                std::this_thread::sleep_until(next_tick);
            } else {
                next_tick = t_after;
            }
        };
        bool prev_a = false, prev_y = false, prev_back = false, prev_l3 = false, prev_r3 = false;

        while (rclcpp::ok()) {
            auto t_now = std::chrono::steady_clock::now();
            double dt = std::chrono::duration<double>(t_now - t_prev).count();
            t_prev = t_now;
            dt = std::clamp(dt, 0.001, 0.1);

            if (!has_joy_) {
                wait_next_tick();
                continue;
            }

            sensor_msgs::msg::Joy joy;
            { std::lock_guard<std::mutex> lk(joy_mu_); joy = joy_; }

            // --- Button handling ----------------------------------------
            if (joy.buttons.size() > 7) {
                if (joy.buttons[7]) {
                    RCLCPP_INFO(log, "Start: stopping teleop and returning home");
                    jog_active_ = false;
                    resetMotionStateFromFeedback(true);
                    publishHoldTrajectory(STOP_HOLD_TIME);
                    std::this_thread::sleep_for(std::chrono::milliseconds(150));
                    break;
                }
                if (joy.buttons[1]) {
                    RCLCPP_WARN(log, "B: emergency hold and return home");
                    jog_active_ = false;
                    resetMotionStateFromFeedback(true);
                    publishHoldTrajectory(STOP_HOLD_TIME);
                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                    mg->setStartStateToCurrentState();
                    mg->setNamedTarget("home");
                    if (mg->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS)
                        mg->execute(plan);
                    RCLCPP_INFO(log, "Returned home");
                    resetMotionStateFromFeedback(true);
                    jog_active_ = true;
                    t_prev = next_tick = std::chrono::steady_clock::now();
                    continue;
                }
                if (joy.buttons[2]) {
                    RCLCPP_INFO(log, "X: moving to initial pose");
                    jog_active_ = false;
                    resetMotionStateFromFeedback(true);
                    publishHoldTrajectory(STOP_HOLD_TIME);
                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                    mg->setPoseTarget(init_pose);
                    if (mg->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS)
                        mg->execute(plan);
                    RCLCPP_INFO(log, "Returned to initial pose");
                    resetMotionStateFromFeedback(true);
                    jog_active_ = true;
                    t_prev = next_tick = std::chrono::steady_clock::now();
                    continue;
                }
                bool a = joy.buttons[0];
                if (a && !prev_a) {
                    mode_trans_ = !mode_trans_;
                    RCLCPP_INFO(log, "Mode: %s", mode_trans_ ? "translation" : "rotation");
                }
                prev_a = a;

                // Y: speed up, Back: speed down
                bool y = joy.buttons[3];
                if (y && !prev_y && speed_idx_ < (int)SPEED_SCALES.size() - 1) {
                    speed_idx_++;
                    RCLCPP_INFO(log, "Speed up: %.0f%% (%.1fmm/step)",
                        SPEED_SCALES[speed_idx_]*100, lin_step_*SPEED_SCALES[speed_idx_]*1000);
                }
                prev_y = y;
                bool back = joy.buttons[6];
                if (back && !prev_back && speed_idx_ > 0) {
                    speed_idx_--;
                    RCLCPP_INFO(log, "Speed down: %.0f%% (%.1fmm/step)",
                        SPEED_SCALES[speed_idx_]*100, lin_step_*SPEED_SCALES[speed_idx_]*1000);
                }
                prev_back = back;

                bool l3 = joy.buttons.size() > BTN_L3 && joy.buttons[BTN_L3];
                if (l3 && !prev_l3) {
                    publishGripperCommand(gripper_open_pos_, "open");
                }
                prev_l3 = l3;

                bool r3 = joy.buttons.size() > BTN_R3 && joy.buttons[BTN_R3];
                if (r3 && !prev_r3) {
                    publishGripperCommand(gripper_close_pos_, "close");
                }
                prev_r3 = r3;
            }

            if (!jog_active_) {
                wait_next_tick();
                continue;
            }

            // --- Sticks -> normalized task-space velocity (-1..+1) ------
            Eigen::VectorXd raw = Eigen::VectorXd::Zero(6);
            if (joy.axes.size() >= 6) {
                double lx = applyDeadzone(joy.axes[0], DEADZONE);
                double ly = applyDeadzone(joy.axes[1], DEADZONE);
                double rz = applyDeadzone(joy.axes[4], DEADZONE);
                double ry = applyDeadzone(joy.axes[3], DEADZONE);

                double lt = (1.0 - joy.axes[2]) / 2.0;
                double rt = (1.0 - joy.axes[5]) / 2.0;
                double roll_v = lt - rt;
                double pitch_v = 0;
                if (joy.buttons.size() > 5) {
                    if (joy.buttons[4]) pitch_v += 0.6;
                    if (joy.buttons[5]) pitch_v -= 0.6;
                }
                double dx_fine = 0, dz_fine = 0;
                if (joy.axes.size() > 7) {
                    dx_fine = applyDeadzone(joy.axes[6], 0.5) * 0.3;
                    dz_fine = applyDeadzone(joy.axes[7], 0.5) * 0.3;
                }

                if (mode_trans_) {
                    raw[0] = lx + dx_fine;
                    raw[1] = ly;
                    raw[2] = rz + dz_fine;
                    raw[3] = roll_v * 0.4;
                    raw[4] = pitch_v * 0.4;
                    raw[5] = ry * 0.3;
                } else {
                    raw[0] = (lx + dx_fine) * 0.3;
                    raw[1] = ly * 0.3;
                    raw[2] = (rz + dz_fine) * 0.5;
                    raw[3] = roll_v;
                    raw[4] = pitch_v;
                    raw[5] = ry;
                }
            }
            for (int i = 0; i < 6; ++i)
                raw[i] = shapeCommand(raw[i], input_curve_);

            // --- Input smoothing: curve + slew limit + first-order LPF ---
            const double filter_alpha = std::clamp(
                1.0 - std::pow(1.0 - alpha_, dt * ctrl_rate_), 0.0, 1.0);
            const double max_input_delta = input_slew_ * dt;
            for (int i = 0; i < 6; ++i) {
                const double filtered = sv_[i] + filter_alpha * (raw[i] - sv_[i]);
                sv_[i] = moveToward(sv_[i], filtered, max_input_delta);
            }

            double vnorm = sv_.lpNorm<Eigen::Infinity>();
            const bool has_motion_cmd = vnorm >= STOP_CMD_EPS;

            // --- Read current joint feedback ----------------------------
            std::array<double, 6> q_now;
            { std::lock_guard<std::mutex> lk(js_mu_); q_now = cur_q_; }

            for (int i = 0; i < 6; ++i) {
                q_cmd_[i] = std::clamp(q_cmd_[i],
                    q_now[i] - follow_err_limit_, q_now[i] + follow_err_limit_);
            }

            // --- Jacobian velocity IK + acceleration-limited integrate --
            std::vector<double> q_seed(q_cmd_.begin(), q_cmd_.end());
            for (size_t i = 0; i < 6; ++i)
                state->setVariablePosition(JOINT_NAMES[i], q_seed[i]);
            state->update(true);

            double target_scale = SPEED_SCALES[speed_idx_];
            if (speed_tau_ > 1e-6) {
                const double a = std::clamp(1.0 - std::exp(-dt / speed_tau_), 0.0, 1.0);
                speed_scale_cmd_ += a * (target_scale - speed_scale_cmd_);
            } else {
                speed_scale_cmd_ = target_scale;
            }

            Eigen::Vector3d tcp_pos = state->getGlobalLinkTransform("link6_1").translation();
            Eigen::Vector3d tcp_new = tcp_pos;
            Eigen::VectorXd qd_target = Eigen::VectorXd::Zero(6);

            if (has_motion_cmd) {
                Eigen::MatrixXd J;
                state->getJacobian(jmg, link, Eigen::Vector3d::Zero(), J);

                Eigen::VectorXd twist = Eigen::VectorXd::Zero(6);
                twist[0] = sv_[0] * lin_speed_ * speed_scale_cmd_;
                twist[1] = sv_[1] * lin_speed_ * speed_scale_cmd_;
                twist[2] = sv_[2] * lin_speed_ * speed_scale_cmd_;
                twist[3] = sv_[3] * ang_speed_ * speed_scale_cmd_;
                twist[4] = sv_[4] * ang_speed_ * speed_scale_cmd_;
                twist[5] = sv_[5] * ang_speed_ * speed_scale_cmd_;

                // --- Workspace pre-check --------------------------------
                tcp_new = tcp_pos + twist.head<3>() * dt;
                if (clampWorkspace(tcp_new)) {
                    twist.head<3>() = (tcp_new - tcp_pos) / dt;
                    RCLCPP_WARN_THROTTLE(log, *get_clock(), 3000, "Workspace limit reached");
                }

                // DLS pseudoinverse in velocity space to avoid per-frame position jumps
                Eigen::Matrix<double, 6, 6> JJt = J * J.transpose()
                    + DLS_LAMBDA * DLS_LAMBDA * Eigen::Matrix<double, 6, 6>::Identity();
                qd_target = J.transpose() * JJt.ldlt().solve(twist);

                double qd_max = qd_target.lpNorm<Eigen::Infinity>();
                if (qd_max > max_jnt_vel_)
                    qd_target *= max_jnt_vel_ / qd_max;
            }

            const double max_qd_delta = max_jnt_acc_ * dt;
            for (int i = 0; i < 6; ++i)
                qd_cmd_[i] = moveToward(qd_cmd_[i], qd_target[i], max_qd_delta);

            double qd_cmd_max = maxAbs(qd_cmd_);
            if (qd_cmd_max > max_jnt_vel_) {
                const double scale = max_jnt_vel_ / qd_cmd_max;
                for (double& v : qd_cmd_) v *= scale;
                qd_cmd_max = max_jnt_vel_;
            }

            if (!has_motion_cmd && qd_cmd_max < STOP_QDOT_EPS) {
                qd_cmd_.fill(0.0);
                if (was_moving_) {
                    publishHoldTrajectory(STOP_HOLD_TIME);
                    was_moving_ = false;
                }
                sv_ *= 0.75;
                wait_next_tick();
                continue;
            }

            std::vector<double> q_target(6);
            for (int i = 0; i < 6; ++i)
                q_target[i] = q_cmd_[i] + qd_cmd_[i] * dt;

            state->setJointGroupPositions(jmg, q_target);
            state->enforceBounds(jmg);
            state->copyJointGroupPositions(jmg, q_target);

            {
                std::lock_guard<std::mutex> lk(js_mu_);
                for (int i = 0; i < 6; ++i) {
                    qd_cmd_[i] = (q_target[i] - q_cmd_[i]) / dt;
                    q_cmd_[i] = q_target[i];
                    last_q_target_[i] = q_target[i];
                }
                has_last_target_ = true;
            }
            was_moving_ = true;

            std::vector<double> q_vel(qd_cmd_.begin(), qd_cmd_.end());

            // --- Publish trajectory -------------------------------------
            trajectory_msgs::msg::JointTrajectory traj;
            traj.header.stamp = now();
            traj.joint_names = JOINT_NAMES;

            trajectory_msgs::msg::JointTrajectoryPoint pt;
            pt.positions.assign(q_target.begin(), q_target.end());
            pt.velocities.assign(q_vel.begin(), q_vel.end());
            pt.time_from_start = rclcpp::Duration::from_seconds(std::max(dt, 1.0 / ctrl_rate_));
            traj.points.push_back(pt);

            traj_pub_->publish(traj);

            RCLCPP_INFO_THROTTLE(log, *get_clock(), 2000,
                "TCP(%.3f,%.3f,%.3f) |qd|=%.3f speed=%.0f%% mode=%s",
                tcp_new.x(), tcp_new.y(), tcp_new.z(),
                qd_cmd_max, speed_scale_cmd_*100,
                mode_trans_ ? "trans" : "rot");

            wait_next_tick();
        }

        // --- Return Home: keep spin thread running so /joint_states stays fresh ---
        if (rclcpp::ok()) {
            RCLCPP_INFO(log, "Returning home...");
            mg->setStartStateToCurrentState();
            mg->setNamedTarget("home");
            if (mg->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS)
                mg->execute(plan);
        }

        // --- Cleanup ----------------------------------------------------
        spin_ok = false;
        if (spin_th.joinable()) spin_th.join();
        RCLCPP_INFO(log, "====== Teleop control exited ======");
    }

private:
    void resetMotionStateFromFeedback(bool clear_input)
    {
        std::lock_guard<std::mutex> lk(js_mu_);
        q_cmd_ = cur_q_;
        qd_cmd_.fill(0.0);
        last_q_target_ = cur_q_;
        has_last_target_ = true;
        if (clear_input) {
            sv_.setZero();
        }
        speed_scale_cmd_ = SPEED_SCALES[speed_idx_];
        was_moving_ = false;
    }

    void publishHoldTrajectory(double hold_time)
    {
        std::array<double, 6> q_hold;
        {
            std::lock_guard<std::mutex> lk(js_mu_);
            q_hold = has_last_target_ ? last_q_target_ : cur_q_;
        }

        trajectory_msgs::msg::JointTrajectory hold;
        hold.header.stamp = now();
        hold.joint_names = JOINT_NAMES;
        trajectory_msgs::msg::JointTrajectoryPoint pt;
        pt.positions.assign(q_hold.begin(), q_hold.end());
        pt.velocities.assign(6, 0.0);
        pt.time_from_start = rclcpp::Duration::from_seconds(hold_time);
        hold.points.push_back(pt);
        traj_pub_->publish(hold);
    }

    void publishGripperCommand(double position, const char* action)
    {
        sensor_msgs::msg::JointState cmd;
        cmd.header.stamp = now();
        cmd.name.push_back(GRIPPER_JOINT_NAME);
        cmd.position.push_back(position);
        cmd.velocity.push_back(0.0);
        cmd.effort.push_back(gripper_torque_);
        gripper_pub_->publish(cmd);
        RCLCPP_INFO(get_logger(), "Gripper %s: position=%.3frad torque=%.3fNm",
            action, position, gripper_torque_);
    }

    // Speed scale steps: Y increases, Back decreases
    static constexpr std::array<double, 6> SPEED_SCALES = {0.25, 0.5, 1.0, 1.5, 2.0, 3.0};
    std::atomic<int> speed_idx_;  // active step index, default 2 (1.0x)

    double speed_scale_cmd_;
    double lin_step_, ang_step_, max_jnt_vel_, max_jnt_acc_;
    double lin_speed_, ang_speed_, alpha_, input_slew_, input_curve_;
    double speed_tau_, follow_err_limit_, ctrl_rate_, vel_sc_, acc_sc_;
    double gripper_open_pos_, gripper_close_pos_, gripper_torque_;
    std::atomic<bool> mode_trans_, has_joy_, has_joints_, jog_active_, was_moving_;

    std::mutex joy_mu_;
    sensor_msgs::msg::Joy joy_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

    std::mutex js_mu_;
    std::array<double, 6> cur_q_;
    std::array<double, 6> q_cmd_;
    std::array<double, 6> qd_cmd_;
    std::array<double, 6> last_q_target_;
    bool has_last_target_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;

    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gripper_pub_;
    Eigen::VectorXd sv_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<JoyStickController>();
    RCLCPP_INFO(node->get_logger(), "====== Xbox Cartesian teleop node started ======");
    node->run();
    rclcpp::shutdown();
    return 0;
}
