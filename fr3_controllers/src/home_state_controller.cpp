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

#include <fr3_controllers/home_state_controller.hpp>
#include <fr3_controllers/robot_utils.hpp>

#include <cassert>
#include <cmath>
#include <exception>
#include <vector>

namespace fr3_controllers {

controller_interface::InterfaceConfiguration
HomeStateController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  return config;
}

controller_interface::InterfaceConfiguration
HomeStateController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  return config;
}

controller_interface::return_type HomeStateController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& /*period*/) {
 
  if (published) return controller_interface::return_type::OK;

  trajectory_msgs::msg::JointTrajectory msg;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  for (int i = 0; i < num_joints; ++i) {
    msg.joint_names.push_back(arm_id_ + "_joint" + std::to_string(i+1));
    point.positions.push_back(home_state_pos_(i));
  }
  point.time_from_start.sec = 5;
  msg.points.push_back(point);

  trajectory_publisher_->publish(msg);
  published = true;

  return controller_interface::return_type::OK;
}

CallbackReturn HomeStateController::on_init() {
  try {
    auto_declare<std::string>("arm_id", "");
    auto_declare<std::vector<double>>("home_state", {});
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn HomeStateController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  link_to_ = get_node()->get_parameter("link_to").as_string();
  auto home_state_pos = get_node()->get_parameter("home_state").as_double_array();
  if (home_state_pos.empty()) {
    RCLCPP_FATAL(get_node()->get_logger(), "home_state parameter not set");
    return CallbackReturn::FAILURE;
  }
  if (home_state_pos.size() != static_cast<uint>(num_joints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "home_state should be of size %d but is of size %ld",
                 num_joints, home_state_pos.size());
    return CallbackReturn::FAILURE;
  }

  for (int i = 0; i < num_joints; ++i) {
    home_state_pos_(i) = home_state_pos[i];
  }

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

CallbackReturn HomeStateController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {

  published = false;
  std::string topic_name = "/" + link_to_ + "/joint_trajectory";
  trajectory_publisher_ = get_node()->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      topic_name, rclcpp::SystemDefaultsQoS());

  return CallbackReturn::SUCCESS;
}

}  // namespace fr3_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(fr3_controllers::HomeStateController,
                       controller_interface::ControllerInterface)
