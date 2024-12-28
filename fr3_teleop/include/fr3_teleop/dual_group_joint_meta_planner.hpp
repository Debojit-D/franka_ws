#ifndef JOINT_MAPPING_PLANNER_HPP
#define JOINT_MAPPING_PLANNER_HPP

#include "teleop_core/teleop_planners/teleop_planner.hpp"
#include <map>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <cmath>  
#include <chrono>
#include <kdl/chain.hpp>
#include <kdl/chainfksolver.hpp>
#include <kdl/chainiksolver.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainiksolverpos_nr.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <urdf/model.h>
#include <rmw/qos_profiles.h>
#include <memory>
#include <std_msgs/msg/string.hpp>

using namespace teleop_core;

namespace fr3_teleop {

class DualGroupJointMetaPlanner : public teleop_core::TeleopPlanner {
public:
    DualGroupJointMetaPlanner() = default;
    virtual ~DualGroupJointMetaPlanner() = default;

    void configure(const TeleopPlannerConfig& config) override;
    void init() override;
    void update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) override;

private:
    std::vector<std::string> planning_group_names_;

    std::string left_arm_id_;
    std::string right_arm_id_;
    std::string left_base_frame_;
    std::string right_base_frame_;
    std::string left_ee_frame_;
    std::string right_ee_frame_;

    struct ArmSolvers {
        KDL::Chain chain;
        std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver;
        std::unique_ptr<KDL::ChainIkSolverVel_pinv> ik_vel_solver;
        std::unique_ptr<KDL::ChainIkSolverPos_LMA> ik_solver;
    };

    ArmSolvers left_arm_;
    ArmSolvers right_arm_;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr left_robot_description_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr right_robot_description_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr left_joint_state_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr right_joint_state_sub_;
    KDL::JntArray left_joint_seed_;
    KDL::JntArray right_joint_seed_;
    rclcpp::Node::SharedPtr node_;

    bool left_joint_seeds_set;
    bool right_joint_seeds_set;

    void initializeSolvers(ArmSolvers& arm);
    bool solveIK(const ArmSolvers& arm, const KDL::Frame& target_pose, KDL::JntArray& result, bool is_left);
    void leftRobotDescriptionCallback(const std_msgs::msg::String::SharedPtr msg);
    void rightRobotDescriptionCallback(const std_msgs::msg::String::SharedPtr msg);
    void leftJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void rightJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

    // debug vars
    double time_;
    double dt_;
};

} // namespace teleop_core

#endif // JOINT_MAPPING_PLANNER_HPP