#pragma once

#include <controller_interface/controller_interface.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include <eigen3/Eigen/Dense>

#include <array>
#include <mutex>
#include <string>
#include <vector>

namespace iitgn_controllers {

using Vector7d = Eigen::Matrix<double, 7, 1>;
using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

enum ImpedanceMode {
  POSITION_IMPEDANCE,
  TRAJECTORY_IMPEDANCE,
  SINUSOIDAL_IMPEDANCE,
  COMPLIANT_MOTION
};

class ImpedanceController : public controller_interface::ControllerInterface {
public:
  ImpedanceController() = default;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

private:
  // Robot parameters
  static constexpr int num_joints = 7;
  std::string arm_id_;
  std::string robot_description_;

  bool readTargetPositionParamRobust_();

  // -----------------------------
  // Control gains (runtime-tunable)
  // -----------------------------
  Vector7d k_gains_;
  Vector7d d_gains_;
  Vector7d m_gains_;

  // Protect gains during runtime updates (param callback vs realtime update loop)
  mutable std::mutex gains_mutex_;

  // Param callback handle must be stored to keep callback active
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // -----------------------------
  // State variables
  // -----------------------------
  Vector7d q_;             // Current joint positions
  Vector7d dq_;            // Current joint velocities
  Vector7d dq_filtered_;   // Filtered joint velocities
  Vector7d q_desired_;     // Desired joint positions
  Vector7d dq_desired_;    // Desired joint velocities
  Vector7d ddq_desired_;   // Desired joint accelerations
  Vector7d q_target_;      // Target joint positions
  Vector7d initial_q_;     // Initial joint positions

  // -----------------------------
  // External command variables
  // -----------------------------
  Vector7d external_q_target_;     // External command target positions
  Vector7d external_dq_target_;    // External command target velocities
  Vector7d external_ddq_target_;   // External command target accelerations

  Vector7d trajectory_start_q_;    // Starting position for smooth trajectory
  Vector7d trajectory_start_dq_;   // Starting velocity for smooth trajectory

  // -----------------------------
  // Command state
  // -----------------------------
  bool new_command_received_{false};
  bool external_command_active_{false};
  bool direct_tracking_mode_{false};
  geometry_msgs::msg::PoseStamped commanded_pose_;

  // -----------------------------
  // Impedance parameters
  // -----------------------------
  ImpedanceMode impedance_mode_{POSITION_IMPEDANCE};
  double motion_amplitude_{0.5};
  double motion_frequency_{0.2};
  double compliance_factor_{1.0};

  double elapsed_time_{0.0};
  double trajectory_duration_{5.0};
  double external_trajectory_time_{0.0};

  // dt captured from update() period (used by trajectory logic)
  double elapsed_time_step_{0.0};

  // Velocity filter alpha (now a parameter; runtime-changeable)
  double velocity_filter_alpha_{0.1};

  // -----------------------------
  // Parameters from config
  // -----------------------------
  std::vector<double> target_position_;
  std::string command_topic_{"/impedance_command"};

  // -----------------------------
  // Subscribers
  // -----------------------------
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr command_subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_command_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr impedance_config_subscriber_;

  // -----------------------------
  // Safety limits
  // -----------------------------
  static constexpr std::array<double, num_joints> max_torques = {
      87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};

  static constexpr std::array<double, num_joints> joint_limits_lower = {
      -2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973};

  static constexpr std::array<double, num_joints> joint_limits_upper = {
      2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973};

  // -----------------------------
  // Methods
  // -----------------------------
  void updateJointStates();
  void calculateDesiredTrajectory();
  Vector7d calculateImpedanceTorques();

  // Default arg kept, but cpp uses velocity_filter_alpha_ anyway
  void applyVelocityFilter(double alpha = 0.1);

  bool validateJointLimits(const Vector7d& q) const;

  // -----------------------------
  // Callback methods
  // -----------------------------
  void commandCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void jointCommandCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void impedanceConfigCallback(const std_msgs::msg::String::SharedPtr msg);
  void processExternalCommand();
};

}  // namespace iitgn_controllers
