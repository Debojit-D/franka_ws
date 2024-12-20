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

    // Initialize workspace mapping parameters
    robot_center_ = config_.robot_center;  // From configuration
    robot_radius_ = config_.robot_radius;  // From configuration
    human_min_ = config_.human_min;        // From configuration
    human_max_ = config_.human_max;        // From configuration

    // Compute human workspace center and radius
    human_center_ = (human_min_ + human_max_) / 2.0;
    human_radius_ = (human_max_ - human_center_).minCoeff();

    // Compute workspace scaling and offset
    control_scale_ = robot_radius_ / human_radius_;
    std::cout<<control_scale_<<std::endl;
    workspace_offset_ = robot_center_ - control_scale_ * human_center_;

    std::cout << "DualGroupCartesianExoPlanner configured successfully with " << cartesian_group_count << " cartesian groups." << std::endl;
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
            // std::cout<<data.left_wrist_pose.value().translation()<<std::endl;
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

void DualGroupCartesianExoPlanner::updateArmState(
    const std::optional<Eigen::Isometry3d>& wrist_pose,
    Eigen::Isometry3d& cartesian_state,
    double dt,
    std::string group_name) {

    if (wrist_pose.has_value()) {
        // std::cout<<wrist_pose.value().translation()<<std::endl;
        // Map human workspace to robot workspace
        Eigen::Vector3d human_position = wrist_pose.value().translation();
        std::cout<<human_position<<std::endl;
        Eigen::Vector3d mapped_position = human_position * control_scale_ + workspace_offset_;
        std::cout<<mapped_position<<std::endl;
        // Ensure position is within robot's limits -- add in logic for this
  
        // std::cout<<limited_position<<std::endl;
        // Update translation with the limited position
        cartesian_state.translation() = mapped_position;

        // Map and update rotation
        Eigen::Matrix3d human_orientation = wrist_pose.value().rotation();
        Eigen::Matrix3d limited_orientation = human_orientation; // Add safety checks here if needed
        cartesian_state.linear() = limited_orientation;
        cartesian_state.translation().z()-=0.8;

        std::cout<<"Planned states"<<cartesian_state.translation().x()<<" , "<<cartesian_state.translation().y()<<" , "<<cartesian_state.translation().z()<<std::endl;

    } else {
        std::cerr << "Warning: Wrist pose not available for group: " << group_name << std::endl;
    }
}


} // namespace fr3_teleop

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fr3_teleop::DualGroupCartesianExoPlanner, teleop_core::TeleopPlanner)
