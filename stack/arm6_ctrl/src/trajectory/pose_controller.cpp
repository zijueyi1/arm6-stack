// SPDX-License-Identifier: MIT

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


// Execute one probe sequence (down -> back -> right -> left)
bool execute_movement_sequence(
    moveit::planning_interface::MoveGroupInterface& move_group,
    rclcpp::Logger logger,
    moveit::planning_interface::MoveGroupInterface::Plan& my_plan,
    geometry_msgs::msg::Pose& base_pose  // base pose (keeps orientation, updates position)
) {
    // Define four target poses derived from base_pose
    // 1. Move down
    geometry_msgs::msg::Pose pose_down = base_pose;
    pose_down.position.z = 0.06;
    // 2. Move back
    geometry_msgs::msg::Pose pose_back = pose_down;
    pose_back.position.y = 0.187;
    // 3. Move right
    geometry_msgs::msg::Pose pose_right = pose_back;
    pose_right.position.x = 0.187;
    // 4. Move left
    geometry_msgs::msg::Pose pose_left = pose_back;
    pose_left.position.x = -0.187;

    // Sequence of probe poses
    std::vector<std::pair<std::string, geometry_msgs::msg::Pose>> movement_steps = {
        {"down", pose_down},
        {"back", pose_back},
        {"right", pose_right},
        {"left", pose_left}
    };

    // Plan and execute each probe pose
    for (auto& step : movement_steps) {
        std::string step_name = step.first;
        geometry_msgs::msg::Pose target_pose = step.second;

        rclcpp::sleep_for(std::chrono::seconds(3));  // 3 s dwell between moves
        move_group.setPoseTarget(target_pose);

        // Plan trajectory
        bool plan_success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
        if (plan_success) {
            RCLCPP_INFO(logger, "[%s] trajectory planned; executing", step_name.c_str());
            // Extend execution timeout (15 s) to avoid controller timeout
            rclcpp::Duration exec_timeout = rclcpp::Duration::from_seconds(15.0);
            move_group.execute(my_plan);
        } else {
            RCLCPP_ERROR(logger, "[%s] trajectory planning failed! Check pose, workspace, and collisions", step_name.c_str());
            return false;  // Abort current sequence on failure
        }
    }
    return true;  // All probe moves succeeded
}


int main(int argc, char *argv[])
{
    // Initialize ROS 2 node
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("arm6_pose_control_node");
    auto logger = node->get_logger();
    RCLCPP_INFO(logger, "arm6 cartesian pose node ready");

    // Create MoveGroupInterface for planning group arm6
    moveit::planning_interface::MoveGroupInterface move_group(node, "arm6");

    // Configure planning parameters
    move_group.setPlanningTime(15.0);                // planning timeout (s)
    move_group.setNumPlanningAttempts(15);           // IK/planning attempts
    move_group.setGoalPositionTolerance(0.005);      // position tolerance (m)
    move_group.setGoalOrientationTolerance(0.01);    // orientation tolerance (rad)
    move_group.setMaxVelocityScalingFactor(0.3);     // velocity scaling
    move_group.setMaxAccelerationScalingFactor(0.3); // acceleration scaling

    // Set end-effector link name
    std::string ee_link_name = "link6_1";
    move_group.setEndEffectorLink(ee_link_name);

    // Define target pose (position + orientation)
    geometry_msgs::msg::Pose target_pose;

    // Set target position (x/y/z in meters)
    target_pose.position.x = 0.0;
    target_pose.position.y = 0.287;
    target_pose.position.z = 0.14;

    // Set target orientation (RPY in radians -> quaternion)
    double roll = -1.5707;
    double pitch = 0.0;
    double yaw = 0.0;

    // Convert RPY to normalized quaternion
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();
    target_pose.orientation = tf2::toMsg(q);

    // Plan and execute approach to target pose
    rclcpp::sleep_for(std::chrono::seconds(3));
    move_group.setPoseTarget(target_pose);
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if (success) {
        RCLCPP_INFO(logger, "Target pose planned; executing trajectory");
        move_group.execute(my_plan);
    } else {
        RCLCPP_ERROR(logger, "Target pose planning failed! Check:");
        RCLCPP_ERROR(logger, "1. End-effector link name");
        RCLCPP_ERROR(logger, "2. Workspace reachability");
        RCLCPP_ERROR(logger, "3. Collisions or IK feasibility");
    }

    geometry_msgs::msg::Pose base_pose = target_pose;
    // Execute 10 probe cycles
    int total_cycles = 10;
    for (int cycle = 0; cycle < total_cycles; cycle++) {
        RCLCPP_INFO(logger, "\n=====================================");
        RCLCPP_INFO(logger, "Starting motion cycle %d/%d", cycle + 1, total_cycles);
        RCLCPP_INFO(logger, "=====================================");

        // Run one sequence (down -> back -> right -> left)
        bool cycle_success = execute_movement_sequence(move_group, logger, my_plan, base_pose);
        
        if (cycle_success) {
            RCLCPP_INFO(logger, "Motion cycle %d completed", cycle + 1);
        } else {
            RCLCPP_ERROR(logger, "Motion cycle %d failed; stopping loop", cycle + 1);
            break;
        }
    }

    RCLCPP_INFO(logger, "\nCompleted all %d motion cycles", total_cycles);

    // Return to home pose
    RCLCPP_INFO(logger, "Returning to home pose in 5 s...");
    rclcpp::sleep_for(std::chrono::seconds(5));
    move_group.setNamedTarget("home"); // requires "home" in MoveIt SRDF
    success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if (success) {
        move_group.execute(my_plan);
        RCLCPP_INFO(logger, "Returned to home pose");
    }

    // Shutdown node
    RCLCPP_INFO(logger, "Cartesian pose control node finished");
    rclcpp::shutdown();
    return 0;
}