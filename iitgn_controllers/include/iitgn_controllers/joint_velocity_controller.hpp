#pragma once

#include <array>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <sensor_msgs/msg/joint_state.hpp>
#include <franka_msgs/srv/set_full_collision_behavior.hpp>

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace iitgn_controllers {

class JointVelocityController : public controller_interface::ControllerInterface {
 public:
  [[nodiscard]] controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;

  [[nodiscard]] controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;

  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  void velocity_command_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  // -----------------------
  // Configuration / params
  // -----------------------
  static constexpr size_t num_joints = 7;

  std::string arm_id_{"fr3"};
  bool gazebo_{false};                 // if true, skip Franka hardware service calls
  bool set_collision_behavior_{true};  // set default collision thresholds on hardware

  double alpha_{0.1};            // smoothing factor in [0..1]
  double command_timeout_{0.2};  // seconds; watchdog timeout

  // Per-joint velocity limits (rad/s)
  std::array<double, num_joints> max_joint_velocity_{
      {2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0}};

  // -----------------------
  // Runtime state
  // -----------------------
  std::array<double, num_joints> desired_velocities_{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};

  // -----------------------
  // ROS interfaces
  // -----------------------
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr velocity_sub_;

  // Franka collision behavior service client (hardware only)
  rclcpp::Client<franka_msgs::srv::SetFullCollisionBehavior>::SharedPtr collision_client_;
};

}  // namespace iitgn_controllers
