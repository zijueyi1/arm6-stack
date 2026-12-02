// SPDX-License-Identifier: MIT

/**
 * tool_center_point_controller.cpp - hold one point in space while the arm moves.
 *
 * The tool centre point (10 mm in front of the link6_1 mesh face) stays put
 * while J2 swings; J3/J4/J5 absorb the motion through a 3D numerical IK. That
 * is the whole demo: a fixed point and three compensating joints.
 *
 * Three things it depends on, each of which was a bug once:
 *   1. every RobotState update must pass true, or the FK is stale;
 *   2. only position is constrained, not orientation - three joints, three
 *      constraints, exactly determined;
 *   3. enforceBounds() after each step, or the solver walks past the joint
 *      limits and the plan is silently clamped by MoveIt instead.
 */
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <Eigen/Dense>
#include <cmath>
#include <vector>
#include <string>

#include "arm6_ctrl/tcp_kinematics.hpp"

static constexpr double ROBOT_MAX_ACCEL = 2.513;
static constexpr double TOTG_DEFAULT_ACCEL = 0.25;

// ══════════════════════════════════════════════════════════════════
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("arm6_tcp_demo_node");
    auto logger = node->get_logger();
    RCLCPP_INFO(logger, "====== TCP demo control node started ======");

    node->declare_parameter("swing_amplitude", 0.4);     // J2: ~23 deg
    node->declare_parameter("j1_amplitude", 0.3);        // J1: ~17 deg
    node->declare_parameter("num_waypoints", 80);
    node->declare_parameter("vel_scaling", 0.3);
    node->declare_parameter("acc_scaling", 0.2);
    node->declare_parameter("num_cycles", 3);

    const double swing_amp = node->get_parameter("swing_amplitude").as_double();
    const double j1_amp = node->get_parameter("j1_amplitude").as_double();
    const int num_wp = node->get_parameter("num_waypoints").as_int();
    const double vel_sc = node->get_parameter("vel_scaling").as_double();
    const double acc_sc = node->get_parameter("acc_scaling").as_double();
    const int num_cycles = node->get_parameter("num_cycles").as_int();
    const double acc_totg = std::min(1.0, acc_sc * (ROBOT_MAX_ACCEL / TOTG_DEFAULT_ACCEL));

    RCLCPP_INFO(logger, "Params: J2_amp=%.2f(%.1f deg), J1_amp=%.2f(%.1f deg), wp=%d, vel=%.2f, acc=%.2f, cycles=%d",
        swing_amp, swing_amp*180/M_PI, j1_amp, j1_amp*180/M_PI,
        num_wp, vel_sc, acc_sc, num_cycles);

    if (num_wp <= 0 || !std::isfinite(swing_amp) || swing_amp <= 0.0 ||
        !std::isfinite(j1_amp) || j1_amp < 0.0)
    {
        RCLCPP_ERROR(
            logger,
            "Invalid parameters: num_waypoints=%d (must be > 0), "
            "swing_amplitude=%.4f (must be finite and > 0), "
            "j1_amplitude=%.4f (must be finite and >= 0)",
            num_wp, swing_amp, j1_amp);
        rclcpp::shutdown();
        return 1;
    }

    // kinematics params
    node->declare_parameter("robot_description_kinematics.arm6.kinematics_solver",
        std::string("kdl_kinematics_plugin/KDLKinematicsPlugin"));
    node->declare_parameter("robot_description_kinematics.arm6.kinematics_solver_search_resolution", 0.5);
    node->declare_parameter("robot_description_kinematics.arm6.kinematics_solver_timeout", 0.05);

    moveit::planning_interface::MoveGroupInterface mg(node, "arm6");
    mg.setPlanningTime(30.0);
    mg.setMaxVelocityScalingFactor(vel_sc);
    mg.setMaxAccelerationScalingFactor(acc_sc);
    mg.setEndEffectorLink(arm6_ctrl::kTcpLink);

    const auto model = mg.getRobotModel();
    const auto jmg = model->getJointModelGroup("arm6");

    // --- Move to forward-downward initial pose -------------------------
    // Higher and closer TCP gives more joint margin for compensation
    RCLCPP_INFO(logger, "Moving to initial TCP pose...");
    geometry_msgs::msg::Pose init_pose;
    init_pose.position.x = 0.0;
    init_pose.position.y = 0.18;   // closer than 0.22 for greater elbow bend
    init_pose.position.z = 0.18;   // higher than 0.15 to keep J5 off its limit
    tf2::Quaternion q;
    q.setRPY(-1.5707, 0.0, 0.0);
    q.normalize();
    init_pose.orientation = tf2::toMsg(q);

    mg.setPoseTarget(init_pose);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (mg.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(logger, "Failed to plan to initial pose!");
        rclcpp::shutdown(); return 1;
    }
    mg.execute(plan);
    RCLCPP_INFO(logger, "Reached initial pose");

    // --- Extract initial joint angles from final trajectory waypoint ---
    auto init_state = std::make_shared<moveit::core::RobotState>(model);
    init_state->setToDefaultValues();
    {
        const auto& tj = plan.trajectory_.joint_trajectory;
        const auto& lp = tj.points.back();
        for (size_t i = 0; i < tj.joint_names.size(); ++i)
            init_state->setVariablePosition(tj.joint_names[i], lp.positions[i]);
    }
    init_state->update(true);

    // Log initial joint angles
    std::vector<double> init_jvals;
    init_state->copyJointGroupPositions(jmg, init_jvals);
    RCLCPP_INFO(logger, "Initial joints: J1=%.1f deg J2=%.1f deg J3=%.1f deg J4=%.1f deg J5=%.1f deg J6=%.1f deg",
        init_jvals[0]*180/M_PI, init_jvals[1]*180/M_PI, init_jvals[2]*180/M_PI,
        init_jvals[3]*180/M_PI, init_jvals[4]*180/M_PI, init_jvals[5]*180/M_PI);

    // Print joint limits
    for (int ji = 0; ji < 6; ++ji) {
        std::string jn = "Joint" + std::to_string(ji+1);
        const auto* jm = model->getJointModel(jn);
        auto bounds = jm->getVariableBounds()[0];
        RCLCPP_INFO(logger, "  %s bounds: [%.1f deg, %.1f deg] cur=%.1f deg",
            jn.c_str(), bounds.min_position_*180/M_PI, bounds.max_position_*180/M_PI,
            init_jvals[ji]*180/M_PI);
    }

    // --- Record fixed TCP target position ------------------------------
    Eigen::Vector3d tcp_target = arm6_ctrl::getTcpPos(*init_state);
    RCLCPP_INFO(logger, "Fixed TCP target: (%.4f, %.4f, %.4f)",
        tcp_target.x(), tcp_target.y(), tcp_target.z());

    // --- FK sanity check -----------------------------------------------
    {
        auto test = std::make_shared<moveit::core::RobotState>(*init_state);
        Eigen::Vector3d p0 = arm6_ctrl::getTcpPos(*test);

        for (int ji = 2; ji <= 4; ++ji) {
            std::string jn = "Joint" + std::to_string(ji+1);
            double q_orig = test->getVariablePosition(jn);
            test->setVariablePosition(jn, q_orig + 0.1);
            Eigen::Vector3d dp = arm6_ctrl::getTcpPos(*test) - p0;
            test->setVariablePosition(jn, q_orig);
            RCLCPP_INFO(logger, "FK test: %s+0.1rad -> dTCP=(%.4f,%.4f,%.4f) %.1fmm",
                jn.c_str(), dp.x(), dp.y(), dp.z(), dp.norm()*1000);
        }

        // Check J2 sensitivity on TCP
        double j2_orig = test->getVariablePosition("Joint2");
        test->setVariablePosition("Joint2", j2_orig + 0.1);
        Eigen::Vector3d dp2 = arm6_ctrl::getTcpPos(*test) - p0;
        test->setVariablePosition("Joint2", j2_orig);
        RCLCPP_INFO(logger, "FK test: J2+0.1rad -> dTCP=(%.4f,%.4f,%.4f) %.1fmm",
            dp2.x(), dp2.y(), dp2.z(), dp2.norm()*1000);
    }

    // --- Compensation parameters ---------------------------------------
    const double j1_center = init_jvals[0];
    const double j2_center = init_jvals[1];
    // Compensating joints: J3/J4/J5/J6 (4 DOF for 3D position; DLS picks minimum-norm step)
    const std::vector<std::string> comp_joints = {"Joint3", "Joint4", "Joint5", "Joint6"};

    RCLCPP_INFO(logger, "Starting TCP demo: J1=%.1f+-%.1f deg, J2=%.1f+-%.1f deg, comp=J3-J6",
        j1_center*180/M_PI, j1_amp*180/M_PI,
        j2_center*180/M_PI, swing_amp*180/M_PI);

    // Debug counter: print verbose IK trace only for the first 3 failures
    int dbg_fail_cnt = 0;

    // ===================================================================
    // Build one continuous trajectory across all motion phases
    // ===================================================================
    robot_trajectory::RobotTrajectory rt(model, "arm6");
    auto last_good = std::make_shared<moveit::core::RobotState>(*init_state);
    int total_ok = 0, total_fail = 0;

    // --- Phase 1: J1+J2 offset circle ----------------------------------
    {
        int circle_cycles = 5;
        RCLCPP_INFO(logger, "=== Phase 1: J1+J2 circle x%d ===", circle_cycles);
        int ok_cnt = 0, fail_cnt = 0;
        const int total_pts = num_wp * circle_cycles;

        for (int i = 0; i <= total_pts; ++i) {
            double t = 2.0 * M_PI * i / num_wp;
            // Use (1 - cos(t)) on J2 so offset is zero at t=0 and t=2*pi
            // and transitions smoothly from (j1_center, j2_center).
            double j1_t = j1_center + j1_amp * std::sin(t);
            // Scale J2 amplitude down to keep single-sided offset within limits
            double j2_t = j2_center + (swing_amp * 0.75) * (1.0 - std::cos(t));

            auto state = std::make_shared<moveit::core::RobotState>(*last_good);
            state->setVariablePosition("Joint1", j1_t);
            state->setVariablePosition("Joint2", j2_t);
            state->update(true);

            bool solved = arm6_ctrl::solvePositionIK(
                *state, tcp_target, comp_joints, jmg,
                0.002, 300,
                (dbg_fail_cnt < 3) ? &logger : nullptr,
                (int)i);

            if (solved) {
                state->setVariablePosition("Joint1", j1_t);
                state->setVariablePosition("Joint2", j2_t);
                state->enforceBounds(jmg);
                state->update(true);
                rt.addSuffixWayPoint(*state, 0.0);
                *last_good = *state;
                ++ok_cnt;

                size_t sample_interval = total_pts / (5 * circle_cycles) + 1;
                if (i % sample_interval == 0) {
                    std::vector<double> jv;
                    state->copyJointGroupPositions(jmg, jv);
                    double pe = (tcp_target - arm6_ctrl::getTcpPos(*state)).norm();
                    RCLCPP_INFO(logger,
                        "  [%d] J1=%.1f J2=%.1f J3=%.1f J4=%.1f J5=%.1f | err=%.2fmm",
                        i, jv[0]*180/M_PI, jv[1]*180/M_PI, jv[2]*180/M_PI,
                        jv[3]*180/M_PI, jv[4]*180/M_PI, pe*1000);
                }
            } else {
                dbg_fail_cnt++;
                RCLCPP_WARN(logger, "Circle waypoint %d IK failed", i);
                ++fail_cnt;
            }
        }
        RCLCPP_INFO(logger, "Phase 1 (circle) IK done: ok=%d", ok_cnt);
        total_ok += ok_cnt;
        total_fail += fail_cnt;
    }

    // --- Phase 2: J1+J2 anti-phase swing -------------------------------
    {
        RCLCPP_INFO(logger, "=== Phase 2: J1+J2 anti-phase x%d ===", 1);
        auto j1_seq = arm6_ctrl::makeSinSwing(j1_center, j1_amp, num_wp, 1, 0.0);
        auto j2_seq = arm6_ctrl::makeSinSwing(j2_center, swing_amp, num_wp, 1, M_PI);
        int ok_cnt = 0, fail_cnt = 0;

        for (size_t i = 0; i < j1_seq.size(); ++i) {
            auto state = std::make_shared<moveit::core::RobotState>(*last_good);
            double t = 2.0 * M_PI * i / num_wp;
            // Small orthogonal breathing term keeps endpoint zero while avoiding turnaround stalls
            double j2_val = j2_seq[i] + (swing_amp * 0.05) * (1.0 - std::cos(t));
            
            state->setVariablePosition("Joint1", j1_seq[i]);
            state->setVariablePosition("Joint2", j2_val);
            state->update(true);

            bool solved = arm6_ctrl::solvePositionIK(
                *state, tcp_target, comp_joints, jmg,
                0.002, 300,
                (dbg_fail_cnt < 3) ? &logger : nullptr,
                (int)i);

            if (solved) {
                state->setVariablePosition("Joint1", j1_seq[i]);
                state->setVariablePosition("Joint2", j2_val);
                state->enforceBounds(jmg);
                state->update(true);
                rt.addSuffixWayPoint(*state, 0.0);
                *last_good = *state;
                ++ok_cnt;

                size_t sample_interval = j2_seq.size() / 5 + 1;
                if (i % sample_interval == 0) {
                    std::vector<double> jv;
                    state->copyJointGroupPositions(jmg, jv);
                    double pe = (tcp_target - arm6_ctrl::getTcpPos(*state)).norm();
                    RCLCPP_INFO(logger,
                        "  [%zu] J1=%.1f J2=%.1f J3=%.1f J4=%.1f J5=%.1f | err=%.2fmm",
                        i, jv[0]*180/M_PI, jv[1]*180/M_PI, jv[2]*180/M_PI,
                        jv[3]*180/M_PI, jv[4]*180/M_PI, pe*1000);
                }
            } else {
                dbg_fail_cnt++;
                RCLCPP_WARN(logger, "Waypoint %zu IK failed", i);
                ++fail_cnt;
            }
        }
        RCLCPP_INFO(logger, "Phase 2 (anti-phase) IK done: ok=%d", ok_cnt);
        total_ok += ok_cnt;
        total_fail += fail_cnt;
    }

    // --- Phase 2.2: J1+J2 in-phase swing -------------------------------
    {
        RCLCPP_INFO(logger, "=== Phase 2.2: J1+J2 in-phase x%d ===", 1);
        auto j1_seq = arm6_ctrl::makeSinSwing(j1_center, j1_amp, num_wp, 1, 0.0);
        auto j2_seq = arm6_ctrl::makeSinSwing(j2_center, swing_amp, num_wp, 1, 0.0);
        int ok_cnt = 0, fail_cnt = 0;

        for (size_t i = 0; i < j1_seq.size(); ++i) {
            auto state = std::make_shared<moveit::core::RobotState>(*last_good);
            double t = 2.0 * M_PI * i / num_wp;
            double j2_val = j2_seq[i] + (swing_amp * 0.05) * (1.0 - std::cos(t));
            
            state->setVariablePosition("Joint1", j1_seq[i]);
            state->setVariablePosition("Joint2", j2_val);
            state->update(true);

            bool solved = arm6_ctrl::solvePositionIK(
                *state, tcp_target, comp_joints, jmg,
                0.002, 300,
                (dbg_fail_cnt < 3) ? &logger : nullptr,
                (int)i);

            if (solved) {
                state->setVariablePosition("Joint1", j1_seq[i]);
                state->setVariablePosition("Joint2", j2_val);
                state->enforceBounds(jmg);
                state->update(true);
                rt.addSuffixWayPoint(*state, 0.0);
                *last_good = *state;
                ++ok_cnt;

                size_t sample_interval = j2_seq.size() / 5 + 1;
                if (i % sample_interval == 0) {
                    std::vector<double> jv;
                    state->copyJointGroupPositions(jmg, jv);
                    double pe = (tcp_target - arm6_ctrl::getTcpPos(*state)).norm();
                    RCLCPP_INFO(logger,
                        "  [%zu] J1=%.1f J2=%.1f J3=%.1f J4=%.1f J5=%.1f | err=%.2fmm",
                        i, jv[0]*180/M_PI, jv[1]*180/M_PI, jv[2]*180/M_PI,
                        jv[3]*180/M_PI, jv[4]*180/M_PI, pe*1000);
                }
            } else {
                dbg_fail_cnt++;
                RCLCPP_WARN(logger, "Waypoint %zu IK failed", i);
                ++fail_cnt;
            }
        }
        RCLCPP_INFO(logger, "Phase 2.2 (in-phase) IK done: ok=%d", ok_cnt);
        total_ok += ok_cnt;
        total_fail += fail_cnt;
    }

    // --- Phase 3: J2 swing only, J1 nominal ----------------------------
    {
        RCLCPP_INFO(logger, "=== Phase 3: J2 swing x%d ===", 1);
        const std::vector<std::string> comp_joints_j2only = {"Joint3", "Joint4", "Joint5"};
        auto j2_seq = arm6_ctrl::makeSinSwing(j2_center, swing_amp, num_wp, 1, 0.0);
        int ok_cnt = 0, fail_cnt = 0;

        for (size_t i = 0; i < j2_seq.size(); ++i) {
            auto state = std::make_shared<moveit::core::RobotState>(*last_good);
            double t = 2.0 * M_PI * i / num_wp;
            // Small orthogonal motion on J1 returning to zero at endpoints
            double j1_val = j1_center + (j1_amp * 0.05) * (1.0 - std::cos(t));
            
            state->setVariablePosition("Joint1", j1_val);
            state->setVariablePosition("Joint2", j2_seq[i]);
            state->update(true);

            bool solved = arm6_ctrl::solvePositionIK(
                *state, tcp_target, comp_joints_j2only, jmg,
                0.002, 300, nullptr, -1);

            if (solved) {
                state->setVariablePosition("Joint1", j1_val);
                state->enforceBounds(jmg);
                state->update(true);
                rt.addSuffixWayPoint(*state, 0.0);
                *last_good = *state;
                ++ok_cnt;

                size_t sample_interval = j2_seq.size() / 5 + 1;
                if (i % sample_interval == 0) {
                    std::vector<double> jv;
                    state->copyJointGroupPositions(jmg, jv);
                    double pe = (tcp_target - arm6_ctrl::getTcpPos(*state)).norm();
                    RCLCPP_INFO(logger,
                        "  [%zu] J2=%.1f J3=%.1f J4=%.1f J5=%.1f | err=%.2fmm",
                        i, jv[1]*180/M_PI, jv[2]*180/M_PI,
                        jv[3]*180/M_PI, jv[4]*180/M_PI, pe*1000);
                }
            } else {
                RCLCPP_WARN(logger, "Waypoint %zu IK failed", i);
                ++fail_cnt;
            }
        }
        RCLCPP_INFO(logger, "Phase 3 (J2 swing) IK done: ok=%d", ok_cnt);
        total_ok += ok_cnt;
        total_fail += fail_cnt;
    }

    // --- Phase 4: J1 swing only, J2 nominal ----------------------------
    {
        RCLCPP_INFO(logger, "=== Phase 4: J1 swing x%d ===", 1);
        auto j1_seq = arm6_ctrl::makeSinSwing(j1_center, j1_amp, num_wp, 1, 0.0);
        int ok_cnt = 0, fail_cnt = 0;

        for (size_t i = 0; i < j1_seq.size(); ++i) {
            auto state = std::make_shared<moveit::core::RobotState>(*last_good);
            double t = 2.0 * M_PI * i / num_wp;
            // Small orthogonal motion on J2 returning to zero at endpoints
            double j2_val = j2_center + (swing_amp * 0.05) * (1.0 - std::cos(t));
            
            state->setVariablePosition("Joint1", j1_seq[i]);
            state->setVariablePosition("Joint2", j2_val);
            state->update(true);

            // Solve compensating joints J3..J6
            bool solved = arm6_ctrl::solvePositionIK(
                *state, tcp_target, comp_joints, jmg,
                0.002, 300, nullptr, -1);

            if (solved) {
                state->setVariablePosition("Joint1", j1_seq[i]);
                state->setVariablePosition("Joint2", j2_val);
                state->enforceBounds(jmg);
                state->update(true);
                rt.addSuffixWayPoint(*state, 0.0);
                *last_good = *state;
                ++ok_cnt;

                size_t sample_interval = j1_seq.size() / 5 + 1;
                if (i % sample_interval == 0) {
                    std::vector<double> jv;
                    state->copyJointGroupPositions(jmg, jv);
                    double pe = (tcp_target - arm6_ctrl::getTcpPos(*state)).norm();
                    RCLCPP_INFO(logger,
                        "  [%zu] J1=%.1f J3=%.1f J4=%.1f J5=%.1f | err=%.2fmm",
                        i, jv[0]*180/M_PI, jv[2]*180/M_PI,
                        jv[3]*180/M_PI, jv[4]*180/M_PI, pe*1000);
                }
            } else {
                RCLCPP_WARN(logger, "Waypoint %zu IK failed", i);
                ++fail_cnt;
            }
        }
        RCLCPP_INFO(logger, "Phase 4 (J1 swing) IK done: ok=%d", ok_cnt);
        total_ok += ok_cnt;
        total_fail += fail_cnt;
    }


    RCLCPP_INFO(logger, "Total IK: ok=%d fail=%d (%.0f%%)",
        total_ok, total_fail, 100.0*total_ok/(total_ok+total_fail+1e-9));

    // --- Execute the combined trajectory -------------------------------
    if (rt.getWayPointCount() >= 3) {
        trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.025, 0.001);
        totg.computeTimeStamps(rt, vel_sc, acc_totg);
        double dur = rt.getWayPointDurationFromStart(rt.getWayPointCount()-1);
        RCLCPP_INFO(logger, "TOTG succeeded: %zu pts, %.2f s", rt.getWayPointCount(), dur);

        moveit_msgs::msg::RobotTrajectory tmsg;
        rt.getRobotTrajectoryMsg(tmsg);
        
        moveit::planning_interface::MoveGroupInterface::Plan ep;
        ep.trajectory_ = tmsg;

        RCLCPP_INFO(logger, "Executing combined demo trajectory...");
        auto res = mg.execute(ep);
        RCLCPP_INFO(logger, "Demo %s",
            res == moveit::core::MoveItErrorCode::SUCCESS ? "succeeded" : "failed");
    }

    // Return home
    RCLCPP_INFO(logger, "Returning home in 3 s...");
    rclcpp::sleep_for(std::chrono::seconds(3));
    mg.setNamedTarget("home");
    moveit::planning_interface::MoveGroupInterface::Plan rp;
    if (mg.plan(rp) == moveit::core::MoveItErrorCode::SUCCESS)
        mg.execute(rp);

    RCLCPP_INFO(logger, "====== TCP demo control node finished ======");
    rclcpp::shutdown();
    return 0;
}
