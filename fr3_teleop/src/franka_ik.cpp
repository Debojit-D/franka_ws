#include "fr3_teleop/franka_ik.hpp"

using namespace std::chrono_literals;  // for the ms literal

BimanualIKSolver::BimanualIKSolver() 
    : Node("bimanual_ik_solver") 
{
    // Declare and get parameters
    declare_and_get_parameters();
    
    // Create subscriber for robot description with correct QoS settings
    robot_description_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/robot_description",
        rclcpp::QoS(rclcpp::KeepLast(1))
            .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL),
        std::bind(&BimanualIKSolver::robot_description_callback, this, std::placeholders::_1)
    );

    // Create publisher for joint states
    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
        "test_joint_states",
        10
    );

    // timer 
    timer_ = this->create_wall_timer(
      1ms, std::bind(&BimanualIKSolver::timer_callback, this));

    RCLCPP_INFO(get_logger(), "Initialized with parameters:");
    RCLCPP_INFO(get_logger(), "Left Arm ID: %s", left_arm_id_.c_str());
    RCLCPP_INFO(get_logger(), "Right Arm ID: %s", right_arm_id_.c_str());
    RCLCPP_INFO(get_logger(), "Base Frame: %s", base_frame_.c_str());
    RCLCPP_INFO(get_logger(), "Left EE Frame: %s", left_ee_frame_.c_str());
    RCLCPP_INFO(get_logger(), "Right EE Frame: %s", right_ee_frame_.c_str());
}

void BimanualIKSolver::declare_and_get_parameters() {
    // Declare parameters with default values
    this->declare_parameter("left_arm_id", "left_arm");
    this->declare_parameter("right_arm_id", "right_arm");
    this->declare_parameter("base_frame", "base_link");
    this->declare_parameter("left_ee_frame", "left_ee_link");
    this->declare_parameter("right_ee_frame", "right_ee_link");
    this->declare_parameter("robot_description", "");

    // Get parameters
    left_arm_id_ = this->get_parameter("left_arm_id").as_string();
    right_arm_id_ = this->get_parameter("right_arm_id").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    left_ee_frame_ = this->get_parameter("left_ee_frame").as_string();
    right_ee_frame_ = this->get_parameter("right_ee_frame").as_string();
}

void BimanualIKSolver::robot_description_callback(const std_msgs::msg::String::SharedPtr msg) {
    // Parse URDF and create KDL tree
    urdf::Model urdf_model;
    if (!urdf_model.initString(msg->data)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse URDF");
        return;
    }

    KDL::Tree kdl_tree;
    if (!kdl_parser::treeFromUrdfModel(urdf_model, kdl_tree)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to construct KDL tree");
        return;
    }

    // Extract chains for both arms using the parameters
    if (!kdl_tree.getChain(base_frame_, left_ee_frame_, left_arm_.chain)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to get left arm chain from %s to %s", 
                    base_frame_.c_str(), left_ee_frame_.c_str());
        return;
    }
    if (!kdl_tree.getChain(base_frame_, right_ee_frame_, right_arm_.chain)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to get right arm chain from %s to %s", 
                    base_frame_.c_str(), right_ee_frame_.c_str());
        return;
    }

    // Initialize solvers for both arms
    initializeSolvers(left_arm_);
    initializeSolvers(right_arm_);

    RCLCPP_INFO(this->get_logger(), "Successfully initialized IK solvers for both arms");
    RCLCPP_INFO(this->get_logger(), "Left arm chain has %d joints", left_arm_.chain.getNrOfJoints());
    RCLCPP_INFO(this->get_logger(), "Right arm chain has %d joints", right_arm_.chain.getNrOfJoints());
}

void BimanualIKSolver::initializeSolvers(ArmSolvers& arm) {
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

void BimanualIKSolver::timer_callback() {
    if (!left_arm_.ik_solver || !right_arm_.ik_solver) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "IK solvers not initialized yet");
        return;
    }

    // Create example target poses for both arms
    KDL::Frame left_target_pose;
    KDL::Frame right_target_pose;

    // Example poses - adjust these values based on your robot's workspace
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
        publishJointStates(left_result, right_result);
        // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "Published IK solutions");
    } else {
        if (!left_solved) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Failed to solve IK for left arm");
        }
        if (!right_solved) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Failed to solve IK for right arm");
        }
    }
}
bool BimanualIKSolver::solveIK(const ArmSolvers& arm, const KDL::Frame& target_pose, KDL::JntArray& result) {
    KDL::JntArray joint_seed(arm.chain.getNrOfJoints());
    // Initialize seed with zeros or current joint positions
    for (unsigned int i = 0; i < arm.chain.getNrOfJoints(); i++) {
        joint_seed(i) = 0.0;
    }

    return arm.ik_solver->CartToJnt(joint_seed, target_pose, result) >= 0;
}

void BimanualIKSolver::publishJointStates(const KDL::JntArray& left_joints, const KDL::JntArray& right_joints) {
    auto joint_state_msg = std::make_unique<sensor_msgs::msg::JointState>();
    joint_state_msg->header.stamp = this->now();
    
    for (size_t i = 0; i < left_joints.rows(); ++i) {
        joint_state_msg->name.push_back(left_arm_id_ + "_joint" + std::to_string(i+1));
        joint_state_msg->position.push_back(left_joints(i));
    }
    
    for (size_t i = 0; i < right_joints.rows(); ++i) {
        joint_state_msg->name.push_back(right_arm_id_ + "_joint" + std::to_string(i+1));
        joint_state_msg->position.push_back(right_joints(i));
    }

    joint_state_pub_->publish(std::move(joint_state_msg));
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<BimanualIKSolver>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
