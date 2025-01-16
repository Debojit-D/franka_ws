#ifndef JOINT_MAPPING_PLANNER_HPP
#define JOINT_MAPPING_PLANNER_HPP

#include "teleop_core/teleop_planners/teleop_planner.hpp"
#include <map>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <cmath>  
#include <chrono>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <urdf/model.h>
#include <rmw/qos_profiles.h>
#include <memory>
#include <std_msgs/msg/string.hpp>

using namespace teleop_core;

namespace fr3_teleop {

class DualGroupJointMappedExoPlanner : public teleop_core::TeleopPlanner {
public:
    DualGroupJointMappedExoPlanner() = default;
    virtual ~DualGroupJointMappedExoPlanner() = default;

    void configure(const TeleopPlannerConfig& config) override;
    void init() override;
    void update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) override;

private:
    std::vector<std::string> planning_group_names_;


    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr left_robot_description_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr right_robot_description_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr left_joint_state_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr right_joint_state_sub_;

    rclcpp::Node::SharedPtr node_;

    bool left_joint_seeds_set;
    bool right_joint_seeds_set;

    void leftRobotDescriptionCallback(const std_msgs::msg::String::SharedPtr msg);
    void rightRobotDescriptionCallback(const std_msgs::msg::String::SharedPtr msg);
    void leftJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void rightJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

    // debug vars
    double time_;
    double dt_;
    double tolerance_;
};

} // namespace teleop_core

#endif // JOINT_MAPPING_PLANNER_HPP
