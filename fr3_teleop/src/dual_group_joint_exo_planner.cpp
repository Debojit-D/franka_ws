#include "fr3_teleop/dual_group_joint_exo_planner.hpp"
#include <iostream>

#define COS_PI4 0.7071067811865476
#define SIN_PI4 0.7071067811865476
#define COS_3PI8 0.38268343236508984
#define SIN_3PI8 0.9238795325112867
#define COS_PI8 0.9238795325112867
#define SIN_PI8 0.3826834323650898

namespace gripper_rotation {

Eigen::Quaterniond left(Eigen::Quaterniond input_quaternion) {
    Eigen::Quaterniond result = input_quaternion * 
        Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0) * 
        Eigen::Quaterniond(COS_PI8, 0.0, 0.0, SIN_PI8);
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

void DualGroupJointExoPlanner::configure(const TeleopPlannerConfig& config) {
    TeleopPlanner::configure(config);

    // debug init
    time_ = 0.0;
    dt_ = 0.01;

    // hardcore values for now
    left_base_frame_ = "world";
    right_base_frame_ = "world";
    left_ee_frame_ = "fr3_left_link8";
    right_ee_frame_ = "fr3_right_link8";

    if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
    }

    left_joint_seeds_set = false;
    right_joint_seeds_set = false;
    left_joint_seed_ = KDL::JntArray(7);
    right_joint_seed_ = KDL::JntArray(7);

    node_ = std::make_shared<rclcpp::Node>("dual_group_joint_exo_planner_node", "/dummy");
    left_robot_description_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/fr3_left/robot_description",  
        rclcpp::QoS(rclcpp::KeepLast(1))
            .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL), 
        std::bind(&DualGroupJointExoPlanner::leftRobotDescriptionCallback, this, std::placeholders::_1)
    );
    right_robot_description_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/fr3_right/robot_description",  
        rclcpp::QoS(rclcpp::KeepLast(1))
            .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL), 
        std::bind(&DualGroupJointExoPlanner::rightRobotDescriptionCallback, this, std::placeholders::_1)
    );


    left_joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "/fr3_left/joint_states",
        rclcpp::QoS(10),
        std::bind(&DualGroupJointExoPlanner::leftJointStateCallback, this, std::placeholders::_1)
    );
    right_joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "/fr3_right/joint_states",
        rclcpp::QoS(10),
        std::bind(&DualGroupJointExoPlanner::rightJointStateCallback, this, std::placeholders::_1)
    );

}

void DualGroupJointExoPlanner::init() {

}

void DualGroupJointExoPlanner::initializeSolvers(ArmSolvers& arm) {
    // Create solvers for forward and inverse kinematics
    arm.fk_solver = std::make_unique<KDL::ChainFkSolverPos_recursive>(arm.chain);
    arm.ik_vel_solver = std::make_unique<KDL::ChainIkSolverVel_pinv>(arm.chain);
    arm.ik_solver = std::make_unique<KDL::ChainIkSolverPos_LMA>(
        arm.chain
    );
}

bool DualGroupJointExoPlanner::solveIK(const ArmSolvers& arm, 
        const KDL::Frame& target_pose, 
        KDL::JntArray& result,
        bool is_left) {
    KDL::JntArray joint_seed(arm.chain.getNrOfJoints());
    for (unsigned int i = 0; i < arm.chain.getNrOfJoints(); i++) {
        if (is_left)
            joint_seed(i) = left_joint_seed_(i);
        else
            joint_seed(i) = right_joint_seed_(i);
    }

    return arm.ik_solver->CartToJnt(joint_seed, target_pose, result) >= 0;
}

void DualGroupJointExoPlanner::update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) {

    rclcpp::spin_some(node_);

    if (!left_arm_.ik_solver || !right_arm_.ik_solver) {
        std::cout << "Waiting to initialize ik solvers" << std::endl;
        return;
    }

    if (!left_joint_seeds_set || !right_joint_seeds_set) {
        std::cout << "Waiting for initial joint states" << std::endl;
        return ;
    }

    Eigen::Vector3d left_human_ee = data.left_wrist_pose.value().translation();
    Eigen::Vector3d right_human_ee = data.right_wrist_pose.value().translation();
    Eigen::Vector3d left_mapped_ee = left_human_ee;
    Eigen::Vector3d right_mapped_ee = right_human_ee;

    left_mapped_ee.z()+=0.8;
    right_mapped_ee.z()+=0.8; 

    left_mapped_ee.x() *= 1.5;
    right_mapped_ee.x() *= 1.5;

    left_mapped_ee.y() *= 1.5;
    right_mapped_ee.y() *= 1.5;

    Eigen::Matrix3d left_rotation_mat = data.left_wrist_pose.value().linear();
    Eigen::Matrix3d right_rotation_mat = data.right_wrist_pose.value().linear();
    Eigen::Quaterniond left_quat(left_rotation_mat);
    Eigen::Quaterniond right_quat(right_rotation_mat);

    left_quat = gripper_rotation::left(left_quat);
    right_quat = gripper_rotation::right(right_quat);

    const KDL::Frame left_target_pose (
        KDL::Rotation::Quaternion(
            left_quat.x(),
            left_quat.y(),
            left_quat.z(),
            left_quat.w()
        ),
        KDL::Vector(
            left_mapped_ee.x(),
            left_mapped_ee.y(),
            left_mapped_ee.z()
        )
    );

    const KDL::Frame right_target_pose (
        KDL::Rotation::Quaternion(
            right_quat.x(),
            right_quat.y(),
            right_quat.z(),
            right_quat.w()
        ),
        KDL::Vector(
            right_mapped_ee.x(),
            right_mapped_ee.y(),
            right_mapped_ee.z()
        )
    );


    // Solve IK for both arms
    KDL::JntArray left_result(left_arm_.chain.getNrOfJoints());
    KDL::JntArray right_result(right_arm_.chain.getNrOfJoints());

    bool left_solved = solveIK(left_arm_, left_target_pose, left_result, true);
    bool right_solved = solveIK(right_arm_, right_target_pose, right_result, false);

    if (left_solved && right_solved) {
        auto *left_joint_state = static_cast<std::vector<double>*>(planned_states["left_arm"]);
        auto *right_joint_state = static_cast<std::vector<double>*>(planned_states["right_arm"]);

        left_joint_state->clear();
        right_joint_state->clear();


        std::vector<double> max_limits = {
            2.7437,  // Joint 1
            1.7837,  // Joint 2
            2.9007,  // Joint 3
            -0.1518, // Joint 4
            2.8065,  // Joint 5
            4.5169,  // Joint 6
            3.0159   // Joint 7
        };

        std::vector<double> min_limits = {
            -2.7437, // Joint 1
            -1.7837, // Joint 2
            -2.9007, // Joint 3
            -3.0421, // Joint 4
            -2.8065, // Joint 5
            0.5445,  // Joint 6
            -3.0159  // Joint 7
        };
        for (int i = 0; i < left_result.rows(); ++i) {

            double clipped_value = std::clamp(left_result(i), min_limits[i]+0.3, max_limits[i]-0.3);
            left_joint_state->push_back(clipped_value);
        }

        for (int i = 0; i < right_result.rows(); ++i) {
            right_joint_state->push_back(right_result(i));
        }
    }else {
        if (!left_solved){
            std::cout << "left IK failed" << std::endl;
        }if (!right_solved){
            std::cout << "right IK failed" << std::endl;
        }
    }


    auto *left_gripper_width = static_cast<std::vector<double>*>(planned_states["left_gripper"]);
    left_gripper_width->clear();
    left_gripper_width->push_back(0.08 * (1 - data.left_gripper.value().width));

    auto *right_gripper_width = static_cast<std::vector<double>*>(planned_states["right_gripper"]);
    right_gripper_width->clear();
    right_gripper_width->push_back(0.08 * (1 - data.right_gripper.value().width));

    time_ += dt_;
}

void DualGroupJointExoPlanner::leftRobotDescriptionCallback(const std_msgs::msg::String::SharedPtr msg) {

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
    if (!kdl_tree.getChain(left_base_frame_, left_ee_frame_, left_arm_.chain)) {
        std::cerr << "Failed to get left arm chain from " << left_base_frame_ << " to " << left_ee_frame_ << std::endl;
        return;
    }
    initializeSolvers(left_arm_);
    std::cout << "Successfully initialized left chain" << std::endl;
}

void DualGroupJointExoPlanner::rightRobotDescriptionCallback(const std_msgs::msg::String::SharedPtr msg) {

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

    if (!kdl_tree.getChain(right_base_frame_, right_ee_frame_, right_arm_.chain)) {
        std::cerr << "Failed to get right arm chain from " << right_base_frame_ << " to " << right_ee_frame_ << std::endl;
        return;
    }

    initializeSolvers(right_arm_);
    std::cout << "Successfully initialized right chain" << std::endl;
}

void DualGroupJointExoPlanner::leftJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {

    for (int i = 0; i < msg->name.size(); ++i) {
        int idx = msg->name[i][msg->name[i].size()-1] - '1';
        if (msg->name[i].find("left") != std::string::npos) 
          left_joint_seed_(idx) = msg->position[i];
    }
    left_joint_seeds_set = true;
}


void DualGroupJointExoPlanner::rightJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {

    for (int i = 0; i < msg->name.size(); ++i) {
        int idx = msg->name[i][msg->name[i].size()-1] - '1';
        if (msg->name[i].find("right") != std::string::npos) 
          right_joint_seed_(idx) = msg->position[i];
    }
    right_joint_seeds_set = true;
}

}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fr3_teleop::DualGroupJointExoPlanner, teleop_core::TeleopPlanner)
