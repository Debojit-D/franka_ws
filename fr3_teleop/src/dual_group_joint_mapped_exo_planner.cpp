#include "fr3_teleop/dual_group_joint_mapped_exo_planner.hpp"
#include <iostream>

#define COS_PI4 0.7071067811865476
#define SIN_PI4 0.7071067811865476
#define COS_3PI8 0.38268343236508984
#define SIN_3PI8 0.9238795325112867
#define COS_PI8 0.9238795325112867
#define SIN_PI8 0.3826834323650898



namespace fr3_teleop {

void DualGroupJointMappedExoPlanner::configure(const TeleopPlannerConfig& config) {
    TeleopPlanner::configure(config);

    // debug init
    time_ = 0.0;
    dt_ = 0.01;
    tolerance_ = 0.25;

    if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
    }

     left_joint_seeds_set = false;
    right_joint_seeds_set = false;

    node_ = std::make_shared<rclcpp::Node>("dual_group_joint_exo_planner_node", "/dummy");
    left_robot_description_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/fr3_left/robot_description",  
        rclcpp::QoS(rclcpp::KeepLast(1))
            .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL), 
        std::bind(&DualGroupJointMappedExoPlanner::leftRobotDescriptionCallback, this, std::placeholders::_1)
    );
    right_robot_description_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/fr3_right/robot_description",  
        rclcpp::QoS(rclcpp::KeepLast(1))
            .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL), 
        std::bind(&DualGroupJointMappedExoPlanner::rightRobotDescriptionCallback, this, std::placeholders::_1)
    );


    left_joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "/fr3_left/joint_states",
        rclcpp::QoS(10),
        std::bind(&DualGroupJointMappedExoPlanner::leftJointStateCallback, this, std::placeholders::_1)
    );
    right_joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "/fr3_right/joint_states",
        rclcpp::QoS(10),
        std::bind(&DualGroupJointMappedExoPlanner::rightJointStateCallback, this, std::placeholders::_1)
    );

}

void DualGroupJointMappedExoPlanner::init() {

}



void DualGroupJointMappedExoPlanner::update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) {

  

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
        //Joint mapping theta_new = K*theta + offset

        std::vector<double> left_states(7);
        std::vector<double> right_states(7);
    
    if (data.left_controller_joint_states.has_value()) 
    {
    const Eigen::VectorXd& left_joint_states = *data.left_controller_joint_states;
    
    if (left_joint_states.size() > 0) {
        
        //EXO MODE
        left_states[0] = -1.0*(left_joint_states.coeff(0))+1.54;
        left_states[1] = 1.0*(left_joint_states.coeff(1)+1.54);
        left_states[2] = +1.0*(left_joint_states.coeff(2));
        left_states[3] = left_joint_states.coeff(4)+1.54-1.7-0.0;//(std::abs(1.54-left_joint_states.coeff(1)));
        left_states[4] = left_joint_states.coeff(5);
        left_states[5] = -1.0*(left_joint_states.coeff(6))+1.54;
        left_states[6] = -1.0*left_joint_states.coeff(7);
        //EXO MODE

        //    //GELLO MODE
        // left_states[0] = 1.0*(left_joint_states.coeff(0));
        // left_states[1] = 1.0*(left_joint_states.coeff(1));
        // left_states[2] = 1.0*(left_joint_states.coeff(2));
        // left_states[3] =1.0*left_joint_states.coeff(3);
        // left_states[4] =1.0*left_joint_states.coeff(4);
        // left_states[5] =1.0*(left_joint_states.coeff(5));
        // left_states[6] =1.0*left_joint_states.coeff(6);
        // //GELLO MODE

        std::cout << "Set left joint group plan" << std::endl;
    } else {
        std::cerr << "The teleop data is empty!" << std::endl;
    }
    }
    else {
    std::cerr << "left joint group is not planned!" << std::endl;
    }


     if (data.right_controller_joint_states.has_value()) 
    {
    const Eigen::VectorXd& right_joint_states = *data.right_controller_joint_states;
    
    if (right_joint_states.size() > 0) {

        //EXO MODE
        right_states[0] = -1.0*(right_joint_states.coeff(0))-1.54;
        right_states[1] = -(right_joint_states.coeff(1)-1.54 + 0.5);
        right_states[2] = -1.0*(right_joint_states.coeff(2));
        right_states[3] = -1.0*right_joint_states.coeff(4)+1.54-1.7;
        right_states[4] = -1.0*right_joint_states.coeff(5);
        right_states[5] = 1.0*(right_joint_states.coeff(6))+1.54;
        right_states[6] = -1.0*right_joint_states.coeff(7);
        //EXO MODE

        // // GELLO MODE
        // right_states[0] = 1.0*(right_joint_states.coeff(0));
        // right_states[1] = 1.0*(right_joint_states.coeff(1));
        // right_states[2] = 1.0*(right_joint_states.coeff(2));
        // right_states[3] =1.0*right_joint_states.coeff(3);
        // right_states[4] =1.0*right_joint_states.coeff(4);
        // right_states[5] =1.0*(right_joint_states.coeff(5));
        // right_states[6] =1.0*right_joint_states.coeff(6);

        // left_states[0] = -1.0*(right_joint_states.coeff(0)-1.54);
        // left_states[1] = 1.0*(right_joint_states.coeff(1));
        // left_states[2] = -1.0*(right_joint_states.coeff(2));
        // left_states[3] =-1.0*right_joint_states.coeff(3);
        // left_states[4] =-1.0*right_joint_states.coeff(4);
        // left_states[5] =-1.0*(right_joint_states.coeff(5));
        // left_states[6] =1.0*right_joint_states.coeff(6);
        // //GELLO MODE


        std::cout << "Set right joint group plan" << std::endl;
    } else {
        std::cerr << "The teleop data is empty!" << std::endl;
    }
    }
    else {
    std::cerr << "right joint group is not planned!" << std::endl;
    }

        
     //Clipping max and min values
    for (int i = 0; i < left_states.size(); ++i) {

        double clipped_value = std::clamp(left_states[i], min_limits[i]+tolerance_, max_limits[i]-tolerance_);
        left_joint_state->push_back(clipped_value);
    }

    for (int i = 0; i < right_states.size(); ++i) {
        double clipped_value = std::clamp(right_states[i], min_limits[i]+tolerance_, max_limits[i]-tolerance_);
        right_joint_state->push_back(clipped_value);
    }
    
    auto *left_gripper_width = static_cast<std::vector<double>*>(planned_states["left_gripper"]);
    left_gripper_width->clear();
    left_gripper_width->push_back(data.left_gripper.value().width);

    auto *right_gripper_width = static_cast<std::vector<double>*>(planned_states["right_gripper"]);
    right_gripper_width->clear();
    right_gripper_width->push_back(data.right_gripper.value().width);

    time_ += dt_;
}

void DualGroupJointMappedExoPlanner::leftRobotDescriptionCallback(const std_msgs::msg::String::SharedPtr msg) {

    // Parse URDF and create KDL tree
    urdf::Model urdf_model;
    if (!urdf_model.initString(msg->data)) {
        std::cerr << "Failed to parse URDF" << std::endl;
        return;
    }
}

void DualGroupJointMappedExoPlanner::rightRobotDescriptionCallback(const std_msgs::msg::String::SharedPtr msg) {

    // Parse URDF and create KDL tree
    urdf::Model urdf_model;
    if (!urdf_model.initString(msg->data)) {
        std::cerr << "Failed to parse URDF" << std::endl;
        return;
    }
}

void DualGroupJointMappedExoPlanner::leftJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {

    left_joint_seeds_set = true;
}


void DualGroupJointMappedExoPlanner::rightJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {

    right_joint_seeds_set = true;
}

}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fr3_teleop::DualGroupJointMappedExoPlanner, teleop_core::TeleopPlanner)
