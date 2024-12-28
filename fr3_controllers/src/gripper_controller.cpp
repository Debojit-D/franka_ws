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

#include <fr3_controllers/gripper_controller.hpp>
#include <fr3_controllers/robot_utils.hpp>

#include <cassert>
#include <cmath>
#include <exception>
#include <string>

#include <Eigen/Eigen>

namespace fr3_controllers {

controller_interface::InterfaceConfiguration
GripperController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  return config;
}

controller_interface::InterfaceConfiguration
GripperController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  return config;
}

controller_interface::return_type GripperController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& /*period*/) {

  if (!got_teleop_motion) return controller_interface::return_type::OK;

  if (trigger == 0) {
    width = 0.0;
  }else {
    width = 0.8;
  }

  speed = 0.5;
  force = 0.0;

  if (prev_width != width)  
    send_goal();
  prev_width = width;
  return controller_interface::return_type::OK;
}

CallbackReturn GripperController::on_init() {
  try {
    auto_declare<std::string>("arm_id", "");
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn GripperController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  
  prev_width = -1;
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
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

  gripper_id_ = "/" + arm_id_ + "/" + arm_id_ + "_gripper";
  motion_plan_ = get_node()->create_subscription<teleop_interfaces::msg::TeleopMotionPlan>(
      "/teleop_motion_plan", 
      rclcpp::SystemDefaultsQoS(),
      std::bind(&GripperController::teleop_motion_plan_callback, this, std::placeholders::_1)
  );

  client_ = rclcpp_action::create_client<franka_msgs::action::Grasp>(get_node(), gripper_id_ + "/grasp");


  while (!client_->wait_for_action_server(100ms)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Waiting for action server to be available...");
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn GripperController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  
  width = 0.0;
  speed = 0.1;
  force = 50.0;

  send_goal();

  return CallbackReturn::SUCCESS;
}

void GripperController::send_goal() {
  // Create a goal object
  auto goal = franka_msgs::action::Grasp::Goal();
  goal.width = width;    
  goal.speed = speed;    
  goal.force = force;    

  // Send the goal and define how to handle the result
  auto send_goal_options = rclcpp_action::Client<franka_msgs::action::Grasp>::SendGoalOptions();
  auto this_ = get_node();
  send_goal_options.result_callback = [this_](const rclcpp_action::ClientGoalHandle<franka_msgs::action::Grasp>::WrappedResult & result)
  {
    
  };

  // Send the goal asynchronously
  client_->async_send_goal(goal, send_goal_options);
}

void GripperController::teleop_motion_plan_callback(
    const teleop_interfaces::msg::TeleopMotionPlan::SharedPtr msg) {

  
  teleop_interfaces::msg::JointGroup registered_group;

  if (arm_id_ == "fr3_left") {
    for (auto& group: msg->joint_group_plans) {
      if (group.group_name == "left_gripper") {
        registered_group = group;
        break;
      }
    }
  }else {
    for (auto& group: msg->joint_group_plans) {
      if (group.group_name == "right_gripper") {
        registered_group = group;
        break;
      }
    }
  }

  trigger = registered_group.positions[0];
  got_teleop_motion = true;
}


}  // namespace fr3_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(fr3_controllers::GripperController,
                       controller_interface::ControllerInterface)
