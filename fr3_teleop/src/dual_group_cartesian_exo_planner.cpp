#include "fr3_teleop/dual_group_cartesian_exo_planner.hpp"
#include <iostream>

namespace fr3_teleop {

void DualGroupCartesianExoPlanner::configure(const TeleopPlannerConfig& config) {
    config_ = config;

    // Validate the configuration
    int cartesian_group_count = 0;
    for (const auto& group : config_.planning_groups) {
        if (group.group_type == "cartesian") {
            cartesian_group_count++;
        }
    }

    if (cartesian_group_count != 2) {
        std::cerr << "Warning: DualGroupCartesianExoPlanner requires exactly two Cartesian planning groups" << std::endl;
    }
    std::cout << "DualGroupCartesianExoPlanner configured successfully with " << cartesian_group_count << " cartesian groups." << std::endl;
    // Additional configuration logic can be added here
    // For example, setting up any planner-specific parameters
}

void DualGroupCartesianExoPlanner::init() {
    // Initialize any necessary state
}

void DualGroupCartesianExoPlanner::update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) {
    for (const auto& group : config_.planning_groups) {
        if (group.group_type != "cartesian") {
            std::cerr << "Error: DualGroupCartesianExoPlanner only supports cartesian groups. Skipping " << group.group_name << std::endl;
            continue;
        }

        auto* cartesian_state = static_cast<Eigen::Isometry3d*>(planned_states[group.group_name]);
        if (!cartesian_state) {
            std::cerr << "Error: Planned state for group " << group.group_name << " is null" << std::endl;
            continue;
        }

        if (group.group_name == "left_arm") {
            updateArmState(data.left_wrist_pose, *cartesian_state, dt,"left_arm");
        } else if (group.group_name == "right_arm") {
            updateArmState(data.right_wrist_pose, *cartesian_state, dt,"right_arm");
        } else {
            std::cerr << "Warning: Unknown group " << group.group_name << " for DualGroupCartesianExoPlanner" << std::endl;
        }
        
        std::cout << "DualGroupCartesianExoPlanner: Planned state for group " << group.group_name << " updated successfully" << std::endl;

    }

    // Add any dual-arm coordination logic here
}

void DualGroupCartesianExoPlanner::updateArmState(const std::optional<Eigen::Isometry3d>& wrist_pose, Eigen::Isometry3d& cartesian_state, double dt, std::string group_name) {
    if (wrist_pose.has_value()) {
        cartesian_state = wrist_pose.value();

    if (group_name == "left_arm") {
    
     // Create a circular trajectory along z
        static double time = 0.0;
        double radius = 0.15;
        cartesian_state.translation().x() = 0.3+radius * std::cos(2 * M_PI * 1.2 * time);
        cartesian_state.translation().y() = 0.24+radius * std::sin(2 * M_PI * 0.3 * time);
        cartesian_state.translation().z() = 0.3;
        time += dt;
    }
   else if (group_name == "right_arm") {
        // Vary the cartesian_state with a sine function based on dt
        static double time = 0.0;
        double sine_variation = 0.1 * std::sin(2 * M_PI * 0.5 * time);
        cartesian_state.translation().x() = 0.3 + sine_variation;
        cartesian_state.translation().y() = -0.4;
        cartesian_state.translation().z() = 0.1;

        // Vary the orientation (roll, pitch, yaw) by ±20 degrees
        double roll_variation = 20.0 * (M_PI / 180.0) * std::sin(2 * M_PI * 0.5 * time);
        double pitch_variation = 20.0 * (M_PI / 180.0) * std::sin(2 * M_PI * 0.5 * time);
        double yaw_variation = 20.0 * (M_PI / 180.0) * std::sin(2 * M_PI * 0.5 * time);

        Eigen::AngleAxisd rollAngle(roll_variation, Eigen::Vector3d::UnitX());
        Eigen::AngleAxisd pitchAngle(pitch_variation, Eigen::Vector3d::UnitY());
        Eigen::AngleAxisd yawAngle(yaw_variation, Eigen::Vector3d::UnitZ());

        cartesian_state.rotate(yawAngle * pitchAngle * rollAngle);

        time += dt;
    }

    } 
    else {
        std::cerr << "Warning: Wrist pose not available" << std::endl;
    }
}

} // namespace fr3_teleop

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fr3_teleop::DualGroupCartesianExoPlanner, teleop_core::TeleopPlanner)
