#pragma once

#include <array>
#include <mutex>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <franka_semantic_components/franka_cartesian_pose_interface.hpp>
#include <franka_semantic_components/franka_robot_model.hpp>

#include <eigen3/Eigen/Dense>

namespace iitgn_controllers {

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/**
 * SpringController
 *
 * Drop-in complement to ImpedanceController, operating in Cartesian space.
 *
 * The same Python pick-and-place scripts that publish Float64MultiArray joint
 * velocities to the joint_velocity_controller topic are received here.
 * They are mapped through the Jacobian to update a desired Cartesian pose,
 * and a full 6-DOF impedance law generates joint torques:
 *
 *   F   = K_cart * Δx  -  D_cart * ẋ
 *   τ   = Jᵀ*F  +  τ_coriolis  +  τ_nullspace
 *
 * Modes (same as ImpedanceController):
 *   position_impedance   — hold desired Cartesian pose
 *   trajectory_impedance — smooth min-jerk move to target
 *   compliant_motion     — low stiffness, backdriveable
 */
class SpringController : public controller_interface::ControllerInterface {
 public:
  using Vector6d = Eigen::Matrix<double, 6, 1>;
  using Vector7d = Eigen::Matrix<double, 7, 1>;
  using Matrix6d = Eigen::Matrix<double, 6, 6>;

  enum ControllerMode {
    POSITION_IMPEDANCE,
    TRAJECTORY_IMPEDANCE,
    COMPLIANT_MOTION,
  };

  SpringController() = default;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(
      const rclcpp::Time& time,
      const rclcpp::Duration& period) override;

  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  // ---- Constants -----------------------------------------------------------
  static constexpr int num_joints = 7;

  // ---- Safety limits (FR3) -------------------------------------------------
  static constexpr std::array<double, num_joints> max_torques = {
      87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};

  /// FR3 max reach — used for workspace limit check
  static constexpr double k_workspace_limit_{0.855};

  /// Max torque change per control cycle [Nm]
  static constexpr double k_delta_tau_max_{1.0};

  // ---- Robot params --------------------------------------------------------
  std::string arm_id_;
  std::string robot_description_;

  const std::string k_robot_state_interface_name{"robot_state"};
  const std::string k_robot_model_interface_name{"robot_model"};

  // ---- Franka semantic components ------------------------------------------
  std::unique_ptr<franka_semantic_components::FrankaCartesianPoseInterface> franka_cartesian_pose_;
  std::unique_ptr<franka_semantic_components::FrankaRobotModel>             franka_robot_model_;

  // ---- Impedance gains -----------------------------------------------------
  Matrix6d cartesian_stiffness_{Matrix6d::Zero()};
  Matrix6d cartesian_damping_{Matrix6d::Zero()};
  double   nullspace_stiffness_{0.5};
  Vector7d q_d_nullspace_{Vector7d::Zero()};

  // ---- Joint-space state ---------------------------------------------------
  Vector7d q_;
  Vector7d dq_;
  Vector7d dq_filtered_;
  Vector7d initial_q_;
  Vector7d tau_J_d_{Vector7d::Zero()};

  // ---- Desired Cartesian pose ----------------------------------------------
  Eigen::Vector3d    position_d_;
  Eigen::Quaterniond orientation_d_;
  Eigen::Vector3d    position_d_target_;
  Eigen::Quaterniond orientation_d_target_;
  Eigen::Vector3d    initial_position_;
  Eigen::Quaterniond initial_orientation_;
  Eigen::Vector3d    trajectory_start_position_;
  Eigen::Quaterniond trajectory_start_orientation_;

  // ---- External command state ----------------------------------------------
  Eigen::Vector3d    external_position_target_;
  Eigen::Quaterniond external_orientation_target_;

  /// Joint velocity commands from Python scripts [rad/s]
  Vector7d dq_cmd_{Vector7d::Zero()};

  bool new_command_received_{false};
  bool external_command_active_{false};
  bool velocity_only_streaming_{false};

  double external_trajectory_time_{0.0};

  // ---- Mode + timing -------------------------------------------------------
  ControllerMode impedance_mode_{POSITION_IMPEDANCE};

  double compliance_factor_{0.5};
  double trajectory_duration_{5.0};
  double elapsed_time_{0.0};
  double elapsed_time_step_{0.0};
  double initial_robot_time_{0.0};
  double robot_time_{0.0};

  // ---- Filters -------------------------------------------------------------
  double filter_gain_{0.005};
  double velocity_filter_alpha_{0.1};

  // ---- Init flag -----------------------------------------------------------
  bool initialization_flag_{true};

  // ---- Topics --------------------------------------------------------------
  std::string command_topic_{"/spring_command"};
  std::string cmd_topic_{"/NS_1/joint_velocity_controller/commands"};

  // ---- Subscribers ---------------------------------------------------------
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr       command_subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr          joint_command_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr                 impedance_config_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr      vel_cmd_subscriber_;

  /// Protects dq_cmd_ and command flags across subscriber and RT threads
  std::mutex command_mutex_;

  // ---- Methods -------------------------------------------------------------
  void updateJointStates();
  void calculateDesiredCartesianTrajectory();
  Vector7d calculateCartesianImpedanceTorques();
  void processExternalCommand();
  void applyVelocityFilter(double alpha);
  bool validateCartesianLimits(const Eigen::Vector3d& position) const;
  Vector7d saturateTorqueRate(const Vector7d& tau_d_calculated, const Vector7d& tau_J_d);

  // ---- Callbacks -----------------------------------------------------------
  void commandCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void jointCommandCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void cartesianVelCmdCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg);
  void impedanceConfigCallback(const std_msgs::msg::String::SharedPtr msg);
};

}  // namespace iitgn_controllers