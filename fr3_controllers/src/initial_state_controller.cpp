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

#include <fr3_controllers/initial_state_controller.hpp>
#include <fr3_controllers/robot_utils.hpp>

#include <cassert>
#include <cmath>
#include <exception>
#include <vector>

namespace fr3_controllers {

controller_interface::InterfaceConfiguration
InitialStateController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  return config;
}

controller_interface::InterfaceConfiguration
InitialStateController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  return config;
}

controller_interface::return_type InitialStateController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& /*period*/) {
 
  if (!got_joint_angles) return controller_interface::return_type::OK;

  if (published) return controller_interface::return_type::OK;

  trajectory_msgs::msg::JointTrajectory msg;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  for (int i = 0; i < num_joints; ++i) {
    msg.joint_names.push_back(arm_id_ + "_joint" + std::to_string(i+1));
    point.positions.push_back(initial_state_pos_(i));
  }
  point.time_from_start.sec = 8;
  msg.points.push_back(point);

  trajectory_publisher_->publish(msg);
  published = true;

  return controller_interface::return_type::OK;
}

CallbackReturn InitialStateController::on_init() {

  try {
    auto_declare<std::string>("arm_id", "");
    auto_declare<std::vector<double>>("Initial_state", {});
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn InitialStateController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  link_to_ = get_node()->get_parameter("link_to").as_string();
  
  motion_plan_ = get_node()->create_subscription<teleop_interfaces::msg::TeleopMotionPlan>(
      "/teleop_motion_plan", 
      rclcpp::SystemDefaultsQoS(),
      std::bind(&InitialStateController::teleop_motion_plan_callback, this, std::placeholders::_1)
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

CallbackReturn InitialStateController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {

  published = false;
  std::string topic_name = "/" + link_to_ + "/joint_trajectory";
  trajectory_publisher_ = get_node()->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      topic_name, rclcpp::SystemDefaultsQoS());

  return CallbackReturn::SUCCESS;
}


void InitialStateController::teleop_motion_plan_callback(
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
    initial_state_pos_(i) = registered_group.positions[i];
  }

  got_joint_angles = true;
}

}  // namespace fr3_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(fr3_controllers::InitialStateController,
                       controller_interface::ControllerInterface)
