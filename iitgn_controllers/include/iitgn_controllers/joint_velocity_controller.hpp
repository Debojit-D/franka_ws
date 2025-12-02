#pragma once

#include <array>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <sensor_msgs/msg/joint_state.hpp>                // for state interfaces
#include <std_msgs/msg/float64_multi_array.hpp>           // for command interface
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
  // Callback for std_msgs/Float64MultiArray commands
  void velocity_command_callback(
      const std_msgs::msg::Float64MultiArray::SharedPtr msg);

  // -----------------------
  // Configuration / params
  // -----------------------
  static constexpr size_t num_joints = 7;

  // Prefix for joint names: e.g. "fr3" -> fr3_joint1, ..., fr3_joint7
  std::string arm_id_{"fr3"};

  // If true, we are in sim (can be used to skip HW-specific stuff if you want later)
  bool gazebo_{false};

  // If true, try to set default Franka collision thresholds on hardware
  bool set_collision_behavior_{true};

  // -----------------------
  // Runtime state
  // -----------------------
  // Desired joint velocities (rad/s), after smoothing
  std::array<double, num_joints> desired_velocities_{
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

  // -----------------------
  // ROS interfaces
  // -----------------------
  // Subscriber to group velocity commands: <controller_name>/commands
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr commands_sub_;

  // Franka collision behavior service client (hardware only)
  rclcpp::Client<franka_msgs::srv::SetFullCollisionBehavior>::SharedPtr collision_client_;
};

}  // namespace iitgn_controllers
