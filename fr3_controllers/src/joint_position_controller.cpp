// Copyright (c) 2023 Franka Robotics GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <fr3_controllers/joint_position_controller.hpp>
#include <fr3_controllers/robot_utils.hpp>

#include <cassert>
#include <cmath>
#include <exception>
#include <string>

#include <Eigen/Eigen>

namespace fr3_controllers {

controller_interface::InterfaceConfiguration
JointPositionController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
  }
  return config;
}

controller_interface::InterfaceConfiguration
JointPositionController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  if (!is_gazebo_) {
    for (int i = 1; i <= num_joints; ++i) {
      config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/" +
                             k_HW_IF_INITIAL_POSITION);
    }
  } else {
    for (int i = 1; i <= num_joints; ++i) {
      config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
    }
  }
  return config;
}

controller_interface::return_type JointPositionController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& /*period*/) {
  
  if (!got_joint_angles) {
    // std::cerr << "Waiting for joint angles to be populated" << std::endl;
    return controller_interface::return_type::OK;
  }

  double alpha = 0.90;

  for (int i = 0; i < num_joints; ++i) {
    command_interfaces_[i].set_value(state_interfaces_.at(i).get_value() * alpha + (1 - alpha) * joint_angles_(i));
  }

  return controller_interface::return_type::OK;
}

CallbackReturn JointPositionController::on_init() {
  try {
    auto_declare<bool>("gazebo", false);
    auto_declare<std::string>("robot_description", "");
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn JointPositionController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  is_gazebo_ = get_node()->get_parameter("gazebo").as_bool();
  arm_id_ = get_node()->get_parameter("arm_id").as_string();

  motion_plan_ = get_node()->create_subscription<teleop_interfaces::msg::TeleopMotionPlan>(
      "/teleop_motion_plan", 
      rclcpp::SystemDefaultsQoS(),
      std::bind(&JointPositionController::teleop_motion_plan_callback, this, std::placeholders::_1)
  );

  auto parameters_client =
      std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "/robot_state_publisher");
  parameters_client->wait_for_service();

  auto future = parameters_client->get_parameters({"robot_description"});
  auto result = future.get();
  if (!result.empty()) {
    robot_description_ = result[0].value_to_string();
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn JointPositionController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  got_joint_angles = false;
  return CallbackReturn::SUCCESS;
}

void JointPositionController::teleop_motion_plan_callback(
    const teleop_interfaces::msg::TeleopMotionPlan::SharedPtr msg) {
  
  teleop_interfaces::msg::JointGroup registered_group;

  if (arm_id_ == "fr3_left") {
    for (auto& group: msg->joint_group_plans) {
      if (group.group_name == "left_arm") {
        registered_group = group;
        break;
      }
    }
  }else {
    for (auto& group: msg->joint_group_plans) {
      if (group.group_name == "right_arm") {
        registered_group = group;
        break;
      }
    }
  }

  for (int i = 0; i < num_joints; ++i) {
    joint_angles_(i) = registered_group.positions[i];
  }

  got_joint_angles = true;
}

}  // namespace fr3_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(fr3_controllers::JointPositionController,
                       controller_interface::ControllerInterface)
