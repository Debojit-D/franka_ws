#pragma once

#include <array>
#include <atomic>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <std_msgs/msg/float64_multi_array.hpp>

// Thread-safe RT buffer (callback thread -> update loop)
#include <realtime_tools/realtime_buffer.h>

using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace iitgn_controllers {

class JointVelocityController : public controller_interface::ControllerInterface {
public:
  [[nodiscard]] controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;

  [[nodiscard]] controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;

  controller_interface::return_type update(
    const rclcpp::Time& time,
    const rclcpp::Duration& period) override;

  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

private:
  void velocity_command_callback(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg);

  // -----------------------
  // Configuration / params
  // -----------------------
  static constexpr size_t num_joints = 7;

  std::string arm_id_{"fr3"};
  bool gazebo_{false};

  // -----------------------
  // Runtime state
  // -----------------------
  // Latest target command used by update() (read from rt_cmd_)
  std::array<double, num_joints> desired_velocities_rt_{{0, 0, 0, 0, 0, 0, 0}};

  // Last command actually SENT to hardware (used for accel/jerk limiting)
  std::array<double, num_joints> last_sent_{{0, 0, 0, 0, 0, 0, 0}};

  // NEW: last acceleration SENT (for jerk limiting => continuous acceleration)
  std::array<double, num_joints> last_acc_{{0, 0, 0, 0, 0, 0, 0}};

  // (Optional) smoothing state in callback thread (EMA on incoming messages)
  std::array<double, num_joints> smoothed_velocities_cb_{{0, 0, 0, 0, 0, 0, 0}};

  // RT buffer for command handoff
  realtime_tools::RealtimeBuffer<std::array<double, num_joints>> rt_cmd_;

  // -----------------------
  // Watchdog state (NO CLOCKS IN update())
  // -----------------------
  std::atomic<bool> new_cmd_{false};
  double time_since_cmd_{0.0};

  // For one-time info logging in callback
  bool saw_first_command_{false};

  // -----------------------
  // ROS interfaces
  // -----------------------
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr commands_sub_;
};

}  // namespace iitgn_controllers
