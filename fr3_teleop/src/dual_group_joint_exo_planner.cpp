#include "fr3_teleop/dual_group_joint_exo_planner.hpp"
#include <iostream>

namespace teleop_core {

void DualGroupJointMetaPlanner::configure(const TeleopPlannerConfig& config) {
    TeleopPlanner::configure(config);

}

void DualGroupJointMetaPlanner::init() {
    // Initialization logic can be added here if needed

    // hardcore values for now
    left_arm_id_ = "fr3_left";
    right_arm_id_ = "fr3_right";
    base_frame_ = "world";
    left_ee_frame_ = "fr3_left_link8";
    right_ee_frame_ = "fr3_right_link8";

}

void DualGroupJointMetaPlanner::initializeSolvers(ArmSolvers& arm) {
    // Create solvers for forward and inverse kinematics
    arm.fk_solver = std::make_unique<KDL::ChainFkSolverPos_recursive>(arm.chain);
    arm.ik_vel_solver = std::make_unique<KDL::ChainIkSolverVel_pinv>(arm.chain);
    arm.ik_solver = std::make_unique<KDL::ChainIkSolverPos_NR>(
        arm.chain,
        *arm.fk_solver,
        *arm.ik_vel_solver,
        100,    // max iterations
        1e-6    // epsilon
    );
}

bool DualGroupJointMetaPlanner::solveIK(const ArmSolvers& arm, const KDL::Frame& target_pose, KDL::JntArray& result) {
    KDL::JntArray joint_seed(arm.chain.getNrOfJoints());
    // Initialize seed with zeros or current joint positions
    for (unsigned int i = 0; i < arm.chain.getNrOfJoints(); i++) {
        joint_seed(i) = 0.0;
    }

    return arm.ik_solver->CartToJnt(joint_seed, target_pose, result) >= 0;
}

void DualGroupJointMetaPlanner::update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) {
    
    if (!left_arm_.ik_solver || !right_arm_.ik_solver) {
        return;
    }

    // Create example target poses for both arms
    KDL::Frame left_target_pose;
    KDL::Frame right_target_pose;

    // Left arm target pose
    left_target_pose.p = KDL::Vector(0.3, 0.2, 0.5);  // position (x, y, z)
    left_target_pose.M = KDL::Rotation::RPY(0, M_PI_2, 0);  // orientation (roll, pitch, yaw)

    // Right arm target pose
    right_target_pose.p = KDL::Vector(0.3, -0.2, 0.5);  // position (x, y, z)
    right_target_pose.M = KDL::Rotation::RPY(0, M_PI_2, 0);  // orientation (roll, pitch, yaw)

    // Solve IK for both arms
    KDL::JntArray left_result(left_arm_.chain.getNrOfJoints());
    KDL::JntArray right_result(right_arm_.chain.getNrOfJoints());

    bool left_solved = solveIK(left_arm_, left_target_pose, left_result);
    bool right_solved = solveIK(right_arm_, right_target_pose, right_result);

    if (left_solved && right_solved) {
        auto *left_joint_state = static_cast<std::vector<double>*>(planned_states["left_arm"]);
        auto *right_joint_state = static_cast<std::vector<double>*>(planned_states["right_arm"]);

        for (int i = 0; i < left_result.rows(); ++i) {
            left_joint_state->push_back(left_result(i));
        }

        for (int i = 0; i < right_result.rows(); ++i) {
            right_joint_state->push_back(right_result(i));
        }
    }else {
        std::cout << "IK failed" << std::endl;
        // RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1, "Failed to solve IK");
    }

}

} // namespace teleop_core

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(teleop_core::DualGroupJointMetaPlanner, teleop_core::TeleopPlanner)