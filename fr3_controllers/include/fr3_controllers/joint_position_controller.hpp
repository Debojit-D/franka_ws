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

#pragma once

#include <string>

#include <Eigen/Eigen>
#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include "teleop_interfaces/msg/teleop_motion_plan.hpp"
#include "teleop_interfaces/msg/joint_group.hpp"
#include "franka_semantic_components/franka_robot_state.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace fr3_controllers {

/**
 * The joint position controller moves in a periodic movement.
 */
class JointPositionController : public controller_interface::ControllerInterface {
 public:
  using Vector7d = Eigen::Matrix<double, 7, 1>;
  [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
      const override;
  [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
      const override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  std::string arm_id_;
  bool real_hardware_{true};
  std::string robot_description_;
  const int num_joints = 7;
  Vector7d joint_angles_;
  const std::string k_HW_IF_INITIAL_POSITION = "initial_joint_position";

  rclcpp::Subscription<teleop_interfaces::msg::TeleopMotionPlan>::SharedPtr motion_plan_;
  rclcpp::Time start_time_;

  void teleop_motion_plan_callback(const teleop_interfaces::msg::TeleopMotionPlan::SharedPtr msg);
  bool got_joint_angles;
};

}  // namespace fr3_controllers
