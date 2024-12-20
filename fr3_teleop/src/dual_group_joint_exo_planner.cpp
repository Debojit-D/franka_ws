#include "fr3_teleop/dual_group_joint_exo_planner.hpp"
#include <iostream>

namespace fr3_teleop {

void DualGroupJointExoPlanner::configure(const TeleopPlannerConfig& config) {
    TeleopPlanner::configure(config);

    // hardcore values for now
    base_frame_ = "world";
    left_ee_frame_ = "fr3_left_link8";
    right_ee_frame_ = "fr3_right_link8";

    if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
    }
    node_ = std::make_shared<rclcpp::Node>("dual_group_joint_exo_planner_node", "/dummy");
    robot_description_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/robot_description",  
        rclcpp::QoS(rclcpp::KeepLast(1))
            .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL), 
        std::bind(&DualGroupJointExoPlanner::robotDescriptionCallback, this, std::placeholders::_1)
    );
}

void DualGroupJointExoPlanner::init() {

}

void DualGroupJointExoPlanner::initializeSolvers(ArmSolvers& arm) {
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

bool DualGroupJointExoPlanner::solveIK(const ArmSolvers& arm, const KDL::Frame& target_pose, KDL::JntArray& result) {
    KDL::JntArray joint_seed(arm.chain.getNrOfJoints());
    // Initialize seed with zeros or current joint positions
    for (unsigned int i = 0; i < arm.chain.getNrOfJoints(); i++) {
        joint_seed(i) = 0.0;
    }

    return arm.ik_solver->CartToJnt(joint_seed, target_pose, result) >= 0;
}

void DualGroupJointExoPlanner::update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) {

    rclcpp::spin_some(node_);

    if (!left_arm_.ik_solver || !right_arm_.ik_solver) {
        std::cout << "Waiting to initialize ik solvers" << std::endl;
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

        left_joint_state->clear();
        right_joint_state->clear();

        for (int i = 0; i < left_result.rows(); ++i) {
            left_joint_state->push_back(left_result(i));
        }

        for (int i = 0; i < right_result.rows(); ++i) {
            right_joint_state->push_back(right_result(i));
        }
    }else {
        std::cout << "IK failed" << std::endl;
    }

}

void DualGroupJointExoPlanner::robotDescriptionCallback(const std_msgs::msg::String::SharedPtr msg) {

    // Parse URDF and create KDL tree
    urdf::Model urdf_model;
    if (!urdf_model.initString(msg->data)) {
        std::cerr << "Failed to parse URDF" << std::endl;
        return;
    }

    KDL::Tree kdl_tree;
    if (!kdl_parser::treeFromUrdfModel(urdf_model, kdl_tree)) {
        std::cerr << "Failed to construct KDL tree" << std::endl;
        return;
    }

    // Extract chains for both arms using the parameters
    if (!kdl_tree.getChain(base_frame_, left_ee_frame_, left_arm_.chain)) {
        std::cerr << "Failed to get left arm chain from " << base_frame_ << " to " << left_ee_frame_ << std::endl;
        return;
    }
    if (!kdl_tree.getChain(base_frame_, right_ee_frame_, right_arm_.chain)) {
        std::cerr << "Failed to get right arm chain from " << base_frame_ << " to " << right_ee_frame_ << std::endl;
        return;
    }

    // Initialize solvers for both arms
    initializeSolvers(left_arm_);
    initializeSolvers(right_arm_);

    std::cout << "Successfully initialized IK solvers for both arms" << std::endl;
}


}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fr3_teleop::DualGroupJointExoPlanner, teleop_core::TeleopPlanner)