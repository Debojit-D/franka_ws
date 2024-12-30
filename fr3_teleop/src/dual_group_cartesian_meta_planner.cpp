
#include "fr3_teleop/dual_group_cartesian_meta_planner.hpp"
#include <iostream>

namespace fr3_teleop {

void DualGroupCartesianMetaPlanner::configure(const TeleopPlannerConfig& config) {
    config_ = config;

    // Validate the configuration
    int cartesian_group_count = 0;
    for (const auto& group : config_.planning_groups) {
        if (group.group_type == "cartesian") {
            cartesian_group_count++;
        }
    }

    if (cartesian_group_count != 2) {
        throw std::runtime_error("DualGroupCartesianMetaPlanner requires exactly two Cartesian planning groups");
    }

    std::cout << "DualGroupCartesianMetaPlanner configured successfully with " << cartesian_group_count << " cartesian groups." << std::endl;

    // Additional configuration logic can be added here
    // For example, setting up any planner-specific parameters
}

void DualGroupCartesianMetaPlanner::init() {
    // Initialize any necessary state
}

void DualGroupCartesianMetaPlanner::update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) {
    for (const auto& group : config_.planning_groups) {
        if (group.group_type != "cartesian") {
            std::cerr << "Error: DualGroupCartesianMetaPlanner only supports cartesian groups. Skipping " << group.group_name << std::endl;
            continue;
        }

        auto* cartesian_state = static_cast<Eigen::Isometry3d*>(planned_states[group.group_name]);
        if (!cartesian_state) {
            std::cerr << "Error: Planned state for group " << group.group_name << " is null" << std::endl;
            continue;
        }

        if (group.group_name == "dummy_left_arm") {
            updateArmState(data.left_wrist_pose, *cartesian_state, dt, "left_arm");
        } else if (group.group_name == "dummy_right_arm") {
            updateArmState(data.right_wrist_pose, *cartesian_state, dt, "right_arm");
        } else {
            std::cerr << "Warning: Unknown group " << group.group_name << " for DualGroupCartesianMetaPlanner" << std::endl;
        }
    }
}

void DualGroupCartesianMetaPlanner::updateArmState(const std::optional<Eigen::Isometry3d>& wrist_pose, Eigen::Isometry3d& cartesian_state, double dt, std::string group_name) {
    if (wrist_pose.has_value()) {
        Eigen::Vector3d human_position = wrist_pose.value().translation();
        Eigen::Vector3d mapped_position = human_position;
        mapped_position.z()-=0.8;
        mapped_position.y()*=1.2;
        mapped_position.x()*=1.2;
        cartesian_state.translation() = mapped_position;
        Eigen::Matrix3d human_orientation = wrist_pose.value().rotation();
        cartesian_state.linear() = human_orientation;

    } 
    else {
        std::cerr << "Warning: Wrist pose not available" << std::endl;
    }
}

} // namespace fr3_teleop

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fr3_teleop::DualGroupCartesianMetaPlanner, teleop_core::TeleopPlanner)
