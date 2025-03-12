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
#include "teleop_interfaces/msg/joint_group.hpp"
#include "teleop_interfaces/msg/teleop_motion_plan.hpp"
#include <sensor_msgs/msg/joint_state.hpp>



using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace fr3_controllers {

/**
 * The joint impedance example moves joint 4 and 5 in a very compliant periodic movement.
 */
class JointImpedanceController : public controller_interface::ControllerInterface {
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
  std::string robot_description_;
  const int num_joints = 7;
  Vector7d q_;
  Vector7d initial_q_;
  Vector7d dq_;
  Vector7d q_goal_;
  Vector7d dq_filtered_;
  Vector7d k_gains_;
  Vector7d d_gains_;
  double elapsed_time_{0.0};
  void updateJointStates();

//   rclcpp::Subscription<teleop_interfaces::msg::TeleopMotionPlan>::SharedPtr motion_plan_;

//   // Subscription for joint angles
//   rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_angles_sub_;

//   // Callback to receive joint angles from the /joint_angles topic.
//   void joint_angles_callback(const sensor_msgs::msg::JointState::SharedPtr msg);




//   void teleop_motion_plan_callback(const teleop_interfaces::msg::TeleopMotionPlan::SharedPtr msg);
//   bool got_joint_angles;
  
// };

  // --- New members for external command handling ---
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr command_sub_;
  Vector7d q_goal_external_;   // Storage for externally commanded joint positions.
  bool got_new_command_{false};  // Flag indicating a new external command has been received.
  void commandCallback(const sensor_msgs::msg::JointState::SharedPtr msg);  // Callback for external command.



};

}  // namespace fr3_controllers
