#include "fr3_teleop/dual_group_cartesian_exo_planner.hpp"
#include <iostream>
#include <Eigen/Geometry>


#define COS_PI4 0.7071067811865476
#define SIN_PI4 0.7071067811865476
#define COS_3PI8 0.38268343236508984
#define SIN_3PI8 0.9238795325112867
#define COS_PI8 0.9238795325112867
#define SIN_PI8 0.3826834323650898

namespace gripper_rotation {

Eigen::Quaterniond left(Eigen::Quaterniond input_quaternion) {
    Eigen::Quaterniond result = input_quaternion * 
        Eigen::Quaterniond(COS_3PI8, 0.0, SIN_3PI8, 0.0) * 
        Eigen::Quaterniond(COS_3PI8, 0.0, 0.0, -SIN_3PI8);

    return result;
}

Eigen::Quaterniond right(Eigen::Quaterniond input_quaternion) {
    Eigen::Quaterniond result = input_quaternion * 
        Eigen::Quaterniond(COS_3PI8, 0.0, SIN_3PI8, 0.0) * 
        Eigen::Quaterniond(COS_3PI8, 0.0, 0.0, -SIN_3PI8);
    return result;
}
};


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

        if (group.group_name == "dummy_left_arm") {
            // std::cout<<data.left_wrist_pose.value().translation()<<std::endl;
            updateArmState(data.left_wrist_pose, *cartesian_state, dt,"left_arm");
        } else if (group.group_name == "dummy_right_arm") {
            updateArmState(data.right_wrist_pose, *cartesian_state, dt,"right_arm");
        } else {
            std::cerr << "Warning: Unknown group " << group.group_name << " for DualGroupCartesianExoPlanner" << std::endl;
        }
        
        // std::cout << "DualGroupCartesianExoPlanner: Planned state for group " << group.group_name << " updated successfully" << std::endl;

    }

    // Add any dual-arm coordination logic here
}

void DualGroupCartesianExoPlanner::updateArmState(
    const std::optional<Eigen::Isometry3d>& wrist_pose,
    Eigen::Isometry3d& cartesian_state,
    double dt,
    std::string group_name) {

    if (wrist_pose.has_value()) {

        Eigen::Vector3d human_position = wrist_pose.value().translation();
        Eigen::Vector3d mapped_position = human_position;
        mapped_position.z() += 0.8;
        mapped_position.x() *= 1.6;
        mapped_position.y() *= 1.6;


        cartesian_state.translation() = mapped_position;

        // Map and update rotation
        Eigen::Matrix3d human_orientation = wrist_pose.value().rotation();

        
        // Convert the rotation matrix to a quaternion
        Eigen::Quaterniond rotation_quaternion(human_orientation);

        // Call gripper_rotation::right on the quaternion
        Eigen::Quaterniond rotated_quaternion = gripper_rotation::left(rotation_quaternion);

        // Update the cartesian_state with the new rotated orientation
        cartesian_state.linear() = rotated_quaternion.toRotationMatrix();


    } else {
        std::cerr << "Warning: Wrist pose not available for group: " << group_name << std::endl;
    }
}


} // namespace fr3_teleop

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fr3_teleop::DualGroupCartesianExoPlanner, teleop_core::TeleopPlanner)