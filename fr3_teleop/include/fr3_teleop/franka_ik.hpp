#ifndef BIMANUAL_IK_SOLVER_HPP
#define BIMANUAL_IK_SOLVER_HPP

#include <rclcpp/rclcpp.hpp>
#include <cmath>  // for M_PI
#include <chrono>
#include <kdl/chain.hpp>
#include <kdl/chainfksolver.hpp>
#include <kdl/chainiksolver.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainiksolverpos_nr.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <urdf/model.h>
#include <rmw/qos_profiles.h>
#include <memory>

class BimanualIKSolver : public rclcpp::Node {
public:
    explicit BimanualIKSolver();
    ~BimanualIKSolver() = default;

private:
    // Parameters
    std::string left_arm_id_;
    std::string right_arm_id_;
    std::string base_frame_;
    std::string left_ee_frame_;
    std::string right_ee_frame_;

    // KDL Solvers for both arms
    struct ArmSolvers {
        KDL::Chain chain;
        std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver;
        std::unique_ptr<KDL::ChainIkSolverVel_pinv> ik_vel_solver;
        std::unique_ptr<KDL::ChainIkSolverPos_NR> ik_solver;
    };

    ArmSolvers left_arm_;
    ArmSolvers right_arm_;
    
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    void robot_description_callback(const std_msgs::msg::String::SharedPtr msg);
    void initializeSolvers(ArmSolvers& arm);
    bool solveIK(const ArmSolvers& arm, const KDL::Frame& target_pose, KDL::JntArray& result);
    void publishJointStates(const KDL::JntArray& left_joints, const KDL::JntArray& right_joints);
    void timer_callback();
    void declare_and_get_parameters();
};

#endif // BIMANUAL_IK_SOLVER_HPP