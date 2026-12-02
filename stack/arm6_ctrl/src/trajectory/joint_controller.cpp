// SPDX-License-Identifier: MIT

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("arm6_joint_control_node");

    // Optional logger setup
    rclcpp::Logger logger = node->get_logger();
    RCLCPP_INFO(logger, "arm6 joint control node ready");
    // Planning group setup
    moveit::planning_interface::MoveGroupInterface move_group(node, "arm6_arm");
    // Motion planning and execution
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    // Planner configuration
    move_group.setPlanningTime(10.0);              // planning timeout (s)
    move_group.setNumPlanningAttempts(10);         // planning attempts
    move_group.setGoalJointTolerance(0.02);        // joint goal tolerance (rad)
    move_group.setMaxVelocityScalingFactor(0.2);   // velocity scaling (0-1)
    move_group.setMaxAccelerationScalingFactor(0.1); // acceleration scaling
    // Joint names
    std::vector<std::string> joint_names = {
        "Joint1", 
        "Joint2", 
        "Joint3",
        "Joint4", 
        "Joint5", 
        "Joint6"
    };    

    // Target joint angles (radians, example values)
    std::vector<double> target_joint_values = {
        0.0,    // Joint1
        -0.785, // Joint2 (~-45 deg)
        0.0,    // Joint3
        0.785,  // Joint4 (~45 deg)
        0.0,    // Joint5
        0.0     // Joint6
    };

    // Validate joint count matches
    if (target_joint_values.size() != joint_names.size()) {
        RCLCPP_ERROR(logger, "Target joint value count does not match joint name count!");
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::sleep_for(std::chrono::seconds(5));
    // Set target joint positions
    move_group.setJointValueTarget(joint_names, target_joint_values);
    bool success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    // Execute on planning success
    if (success) {
        RCLCPP_INFO(logger, "Motion plan succeeded; executing trajectory");
        move_group.execute(my_plan);
    } else {
        RCLCPP_ERROR(logger, "Motion plan failed; check joint limits, collisions, and target!");
    }
    
    // Return to named home pose
    RCLCPP_INFO(logger, "Returning to home pose in 5 s...");
    rclcpp::sleep_for(std::chrono::seconds(5));
    move_group.setNamedTarget("home"); // requires "home" in MoveIt SRDF
    success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if (success) {
        move_group.execute(my_plan);
        RCLCPP_INFO(logger, "Returned to home pose");
    }

    // Shutdown node
    RCLCPP_INFO(logger, "Joint control node finished");
    rclcpp::shutdown();
    return 0;
}