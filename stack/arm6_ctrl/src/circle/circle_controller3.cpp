// SPDX-License-Identifier: MIT

#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>    // sin/cos for circle waypoints
#include <fstream>  // CSV trajectory export
#include <iomanip>  // std::setprecision
#include <cstdlib>  // system()

int main(int argc, char *argv[])
{
    // Initialize ROS 2 node
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("arm6_circle_node");
    node->declare_parameter("trajectory_output_dir", std::string("/tmp"));
    node->declare_parameter("plot_script", std::string(""));
    auto logger = node->get_logger();
    RCLCPP_INFO(logger, "arm6 circle demo node ready");

    // Create MoveGroupInterface instance
    moveit::planning_interface::MoveGroupInterface move_group(node, "arm6");

    // Configure planning parameters (overridable via --ros-args -p)
    // Example: ros2 run arm6_ctrl circle_controller --ros-args -p vel_scaling:=0.3 -p acc_scaling:=0.2
    move_group.setPlanningTime(30.0);
    node->declare_parameter("vel_scaling", 0.2);
    node->declare_parameter("acc_scaling", 0.2);
    node->declare_parameter("y_scale", 1.0);    // Y-axis radius scale (>1 compensates Y tracking lag)
    node->declare_parameter("z_tilt", 0.0);     // Z-axis tilt compensation (compensates base tilt)
    // z_tilt formula: z_cmd = center_z + z_tilt * x
    // If left (x<0) is high and right (x>0) is low, use positive z_tilt (~0.025 for 3 mm over 60 mm radius)
    // Tuning: start at z_tilt:=0.025 and adjust up or down as needed
    const double vel_scaling = node->get_parameter("vel_scaling").as_double();
    const double acc_scaling = node->get_parameter("acc_scaling").as_double();
    // TOTG defaults to 1 rad/s^2 when acceleration_bounded_=false
    // (urdfdom does not parse URDF <limit acceleration=...>, and joint_limits.yaml is only loaded on move_group)
    // Scale acc_scaling by ROBOT_MAX_ACCEL/TOTG_DEFAULT so TOTG respects physical limits,
    // clamping acc_scaling_totg to 1.0 (exact for acc_scaling <= 0.398).
    constexpr double ROBOT_MAX_ACCEL = 2.513;   // rad/s^2 from joint_limits.yaml
    constexpr double TOTG_DEFAULT_ACCEL = 1.0;  // rad/s^2 TOTG default limit
    const double acc_scaling_totg = std::min(1.0, acc_scaling * (ROBOT_MAX_ACCEL / TOTG_DEFAULT_ACCEL));
    RCLCPP_INFO(logger, "Planning params: vel_scaling=%.2f, acc_scaling=%.2f (TOTG scale=%.3f, effective acc=%.3f rad/s^2)",
                vel_scaling, acc_scaling, acc_scaling_totg, acc_scaling_totg * TOTG_DEFAULT_ACCEL);
    move_group.setMaxVelocityScalingFactor(vel_scaling);
    move_group.setMaxAccelerationScalingFactor(acc_scaling);

    // Set end-effector link name
    std::string ee_link_name = "link6_1";
    move_group.setEndEffectorLink(ee_link_name);

    // Define target pose (position + orientation)
    geometry_msgs::msg::Pose target_pose;

    // Set target position (x/y/z in meters)
    target_pose.position.x = 0.0;
    target_pose.position.y = 0.22;
    target_pose.position.z = 0.15;  // 0.15m: keeps J4/J5 centered for symmetric gravity torque

    // Set target orientation (Euler angles -> quaternion)
    double roll = -1.5707;
    double pitch = 0.0;
    double yaw = 0.0;

    // Convert RPY to normalized quaternion
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();
    target_pose.orientation = tf2::toMsg(q);

    // Plan and execute move to circle center
    move_group.setPoseTarget(target_pose);

    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if (success) {
        RCLCPP_INFO(logger, "Center pose planned; executing trajectory");
        move_group.execute(my_plan);
        // Remove sleep_for(1s) to avoid low-frequency PD oscillation before next segment
    } else {
        RCLCPP_ERROR(logger, "Center pose planning failed! Check:");
        RCLCPP_ERROR(logger, "1. End-effector link name");
        RCLCPP_ERROR(logger, "2. Workspace reachability");
        RCLCPP_ERROR(logger, "3. Collisions or IK feasibility");
    }

    // Use target pose as circle center
    geometry_msgs::msg::Pose start_pose = target_pose;
    RCLCPP_INFO(logger, "Circle center pose: x=%.3f, y=%.3f, z=%.3f",
                start_pose.position.x, start_pose.position.y, start_pose.position.z);

    // Define circle parameters
    double circle_radius = 0.06;   // 0.06 m radius (12 cm diameter)
    int num_waypoints = 36;        // 36 control waypoints (10 deg spacing)
                                   // eef_step=1 mm provides dense interpolation (~10 IK points/segment)
    // Geometric pre-compensation: y_scale > 1.0 stretches commanded Y radius to offset tracking lag
    // Override at runtime via: --ros-args -p y_scale:=1.3
    double y_scale = node->get_parameter("y_scale").as_double();
    double z_tilt  = node->get_parameter("z_tilt").as_double();
    double circle_radius_x = circle_radius;
    double circle_radius_y = circle_radius * y_scale;
    double center_x = start_pose.position.x;
    double center_y = start_pose.position.y;
    double center_z = start_pose.position.z;

    // Closed-circle plan eliminates the 90 deg corner at the top of the arc:
    // approach the arc start independently, then execute a closed 360 deg loop
    // starting and ending at v=0 on the perimeter without abrupt direction changes.

    // Circle start point (angle=0: x=center_x, y=center_y+circle_radius_y)
    geometry_msgs::msg::Pose circle_start_pose = start_pose;
    circle_start_pose.position.x = center_x + circle_radius_x * sin(0.0);
    circle_start_pose.position.y = center_y + circle_radius_y * cos(0.0);
    // At angle=0, x=center_x so z_tilt offset is 0
    circle_start_pose.position.z = center_z + z_tilt * (circle_start_pose.position.x - center_x);

    // Approach circle start independently (ends at v=0)
    RCLCPP_INFO(logger, "Moving to circle start pose: (%.3f, %.3f, %.3f)",
                circle_start_pose.position.x, circle_start_pose.position.y, circle_start_pose.position.z);
    move_group.setPoseTarget(circle_start_pose);
    moveit::planning_interface::MoveGroupInterface::Plan approach_plan;
    bool approach_ok = (move_group.plan(approach_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if (approach_ok) {
        move_group.execute(approach_plan);
        RCLCPP_INFO(logger, "Reached circle start pose; preparing closed arc");
    } else {
        RCLCPP_ERROR(logger, "Failed to reach circle start pose; check workspace reachability.");
        rclcpp::shutdown();
        return 1;
    }

    // Generate closed-loop circle waypoints returning to circle_start_pose
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(circle_start_pose);  // start on perimeter (angle=0)

    for (int i = 1; i <= num_waypoints; ++i)
    {
        double angle = 2 * M_PI * i / num_waypoints;
        double wx = center_x + circle_radius_x * sin(angle);
        double wy = center_y + circle_radius_y * cos(angle);
        // Z-tilt compensation: z_cmd = center_z + z_tilt * (x - center_x)
        double wz = center_z + z_tilt * (wx - center_x);

        geometry_msgs::msg::Pose waypoint_pose = start_pose;
        waypoint_pose.position.x = wx;
        waypoint_pose.position.y = wy;
        waypoint_pose.position.z = wz;
        waypoint_pose.orientation = start_pose.orientation;

        waypoints.push_back(waypoint_pose);
    }
    // Final waypoint (i=36, angle=2*pi) closes cleanly back to circle_start_pose
    RCLCPP_INFO(logger, "Circle params: R_x=%.3fm, R_y=%.3fm (y_scale=%.2f), z_tilt=%.4f (Z+/-%.2fmm)",
                circle_radius_x, circle_radius_y, y_scale,
                z_tilt, fabs(z_tilt * circle_radius_x) * 1000.0);

    // Cartesian path planning
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;    // 0 disables joint jumps
    const double eef_step = 0.001;        // 1 mm Cartesian interpolation step
    
    // Compute Cartesian path fraction (0-1, 1 = all waypoints reached)
    double fraction = move_group.computeCartesianPath(
        waypoints,
        eef_step,
        jump_threshold,
        trajectory
    );

    // Time-parameterize and execute if path fraction > 0.9
    if (fraction > 0.9)
    {
        RCLCPP_INFO(logger, "Cartesian circle planned, fraction=%.2f", fraction);

        // ---------------------------------------------------------------
        // computeCartesianPath does not apply velocity/acceleration scaling
        // automatically, so run TOTG explicitly using a reference state seeded
        // from the first trajectory point (avoiding stale getCurrentState()).
        // ---------------------------------------------------------------
        {
            // Build reference RobotState from the robot model
            auto ref_state = std::make_shared<moveit::core::RobotState>(move_group.getRobotModel());
            ref_state->setToDefaultValues();
            // Seed joint positions from first trajectory point
            if (!trajectory.joint_trajectory.points.empty()) {
                const auto& pt    = trajectory.joint_trajectory.points.front();
                const auto& names = trajectory.joint_trajectory.joint_names;
                for (size_t j = 0; j < names.size(); ++j) {
                    ref_state->setJointPositions(names[j], &pt.positions[j]);
                }
            }
            ref_state->update();

            robot_trajectory::RobotTrajectory rt(move_group.getRobotModel(), "arm6");
            rt.setRobotTrajectoryMsg(*ref_state, trajectory);

            // TOTG resampled at 40 Hz (resample_dt=0.025 s vs default 0.1 s)
            // Produces finer trajectory points for smoother low-level interpolation.
            trajectory_processing::TimeOptimalTrajectoryGeneration totg(
                0.025,   // resample_dt: 40 Hz output (default=0.1s=10Hz)
                0.001    // min_angle_change: keep small for smooth arcs (default=0.001)
            );
            bool time_ok = totg.computeTimeStamps(rt, vel_scaling, acc_scaling_totg);

            if (time_ok) {
                rt.getRobotTrajectoryMsg(trajectory);
                // Print total trajectory duration to verify TOTG scaling
                const auto& pts = trajectory.joint_trajectory.points;
                const auto& joint_names = trajectory.joint_trajectory.joint_names;
                double traj_duration = 0.0;
                if (!pts.empty()) {
                    const auto& last = pts.back();
                    traj_duration = last.time_from_start.sec + last.time_from_start.nanosec * 1e-9;
                }
                RCLCPP_INFO(logger, "TOTG succeeded: vel=%.2f, acc_scale=%.3f, eff_acc=%.3f rad/s^2, duration=%.2f s, points=%zu",
                            vel_scaling, acc_scaling_totg, acc_scaling_totg * TOTG_DEFAULT_ACCEL, traj_duration, pts.size());

                // ---------------------------------------------------------------
                // Export trajectory data to CSV for offline plotting
                // Format: time, j1_pos, j1_vel, j1_acc, ...
                // ---------------------------------------------------------------
                const std::string out_dir =
                    node->get_parameter("trajectory_output_dir").as_string();
                const std::string csv_path = out_dir + "/arm6_circle_traj.csv";
                std::ofstream csv(csv_path);
                if (csv.is_open()) {
                    // Write CSV header
                    csv << "time";
                    for (const auto& jname : joint_names) {
                        csv << "," << jname << "_pos"
                            << "," << jname << "_vel"
                            << "," << jname << "_acc";
                    }
                    csv << "\n";
                    csv << std::fixed << std::setprecision(6);

                    for (const auto& pt : pts) {
                        double t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9;
                        csv << t;
                        for (size_t j = 0; j < joint_names.size(); ++j) {
                            double pos = (j < pt.positions.size())     ? pt.positions[j]     : 0.0;
                            double vel = (j < pt.velocities.size())    ? pt.velocities[j]    : 0.0;
                            double acc = (j < pt.accelerations.size()) ? pt.accelerations[j] : 0.0;
                            csv << "," << pos << "," << vel << "," << acc;
                        }
                        csv << "\n";
                    }
                    csv.close();
                    RCLCPP_INFO(logger, "Exported trajectory CSV to: %s (%zu rows)", csv_path.c_str(), pts.size());

                    // Invoke Python plotting script from package share (overridable via plot_script).
                    const std::string plot_out = out_dir + "/arm6_circle_traj.png";
                    std::string plot_script = node->get_parameter("plot_script").as_string();
                    if (plot_script.empty()) {
                        try {
                            plot_script = ament_index_cpp::get_package_share_directory("arm6_ctrl") +
                                "/scripts/plot_circle_traj.py";
                        } catch (const std::exception & e) {
                            RCLCPP_WARN(logger, "Plot script not found: %s", e.what());
                        }
                    }
                    if (!plot_script.empty()) {
                        const std::string plot_cmd =
                            "python3 " + plot_script + " " + csv_path + " " + plot_out + " &";
                        const int ret = system(plot_cmd.c_str());
                        if (ret == 0) {
                            RCLCPP_INFO(logger, "Plot script started; output path: %s", plot_out.c_str());
                        } else {
                            RCLCPP_WARN(logger, "Failed to launch plot script: %s", plot_script.c_str());
                        }
                    }
                } else {
                    RCLCPP_WARN(logger, "Unable to write CSV file: %s", csv_path.c_str());
                }
            } else {
                RCLCPP_WARN(logger, "Time parameterization failed; executing unscaled");
            }
        }
        // ---------------------------------------------------------------

        // Wrap trajectory as MoveIt plan and execute
        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        my_plan.trajectory_ = trajectory;
        RCLCPP_INFO(logger, "Executing closed circle trajectory...");
        move_group.execute(my_plan);
        RCLCPP_INFO(logger, "Closed circle finished at start pose (v=0)");
    }
    else
    {
        RCLCPP_ERROR(logger, "Cartesian circle planning failed, fraction=%.2f!", fraction);
        RCLCPP_ERROR(logger, "Possible causes: 1. out of workspace 2. step/radius too large 3. IK failure");
    }

    // Return to named home pose
    RCLCPP_INFO(logger, "Returning to home pose in 5 s...");
    rclcpp::sleep_for(std::chrono::seconds(5));
    move_group.setNamedTarget("home");
    success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if (success) move_group.execute(my_plan);

    // Shutdown node
    RCLCPP_INFO(logger, "Cartesian circle control node finished");
    rclcpp::shutdown();
    return 0;
}