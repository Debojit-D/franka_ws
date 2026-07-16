#pragma once

#include <array>
#include <mutex>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <std_msgs/msg/string.hpp>

#include <franka_semantic_components/franka_cartesian_pose_interface.hpp>
#include <franka_semantic_components/franka_robot_model.hpp>

#include <eigen3/Eigen/Dense>

namespace iitgn_controllers {

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/**
 * HybridForceMotionController — implements Khatib Eq (47):
 *
 *   Gamma = J0^T [ Lambda0 (Omega*Fm* + Omega_bar*Fs*) + Omega_bar*Fa* ]
 *           + b_tilde0 + g
 *
 * Omega/Omega_bar select, per direction, between:
 *   - motion control (Fm*, Eq 31/32) in free directions
 *   - active force control (Fa*, PI on FT-sensor wrench) in constrained
 *     directions, once contact is confirmed
 *   - pure velocity damping (Fs*, Eq 48) in constrained directions before
 *     contact is confirmed (no reliable force signal yet)
 *
 * Task frame is FIXED here (horizontal table, roller presses along task-frame
 * z). For a curved surface, Omega must be recomputed every cycle from the
 * local surface normal (Section II) — see computeOmega() for the hook.
 */
class HybridForceMotionController : public controller_interface::ControllerInterface {
 public:
  using Vector6d = Eigen::Matrix<double, 6, 1>;
  using Vector7d = Eigen::Matrix<double, 7, 1>;
  using Matrix6d = Eigen::Matrix<double, 6, 6>;
  using Matrix7d = Eigen::Matrix<double, 7, 7>;
  using Jacobian6x7 = Eigen::Matrix<double, 6, 7>;

  enum ContactPhase { FREE_MOTION, APPROACHING_SURFACE, IN_CONTACT };

  HybridForceMotionController() = default;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  // ---- Constants ------------------------------------------------------
  static constexpr int num_joints = 7;
  static constexpr std::array<double, num_joints> max_torques = {
      87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};
  const std::string k_robot_state_interface_name{"robot_state"};
  const std::string k_robot_model_interface_name{"robot_model"};

  // ---- Franka semantic components (give J0, A, b, g, and measured pose) -
  std::unique_ptr<franka_semantic_components::FrankaRobotModel> franka_robot_model_;
  std::unique_ptr<franka_semantic_components::FrankaCartesianPoseInterface> franka_cartesian_pose_;

  std::string arm_id_;
  std::string wrench_topic_;
  std::string command_topic_;
  std::string config_topic_;

  // ---- Task specification (Section II) ---------------------------------
  // constrained_axes_[i]==true  -> direction i (0,1,2=trans xyz, 3,4,5=rot xyz
  // in task frame) is force-controlled once in contact.
  // Fixed task frame R_f_ == identity assumed (task frame aligned with base);
  // change if roller task frame differs from base orientation.
  std::array<bool, 6> constrained_axes_{false, false, true, false, false, false};
  Matrix6d Omega_{Matrix6d::Identity()};
  Matrix6d Omega_bar_{Matrix6d::Zero()};

  // ---- Gains (runtime-tunable, protected by params_mutex_) -------------
  Matrix6d k_p_motion_{Matrix6d::Zero()};   // Eq (31) k_p, block-diagonal
  Matrix6d k_v_motion_{Matrix6d::Zero()};   // Eq (31) k_v
  Matrix6d k_v_force_{Matrix6d::Zero()};    // Eq (48) k_vf, pre-contact damping
  Matrix6d k_fp_{Matrix6d::Zero()};         // force-loop proportional gain
  Matrix6d k_fi_{Matrix6d::Zero()};         // force-loop integral gain
  double   lambda_damping_{5.0};            // Section VIII damped-pseudoinverse lambda
  double   contact_threshold_{0.5};         // N, |f_z| to declare contact
  double   contact_release_ratio_{0.3};     // hysteresis fraction for losing contact
  double   k_delta_tau_max_{1.0};           // Nm per cycle, torque rate limit
  std::mutex params_mutex_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
  rcl_interfaces::msg::SetParametersResult parametersCallback(
      const std::vector<rclcpp::Parameter>& parameters);

  // ---- Measured / desired state ----------------------------------------
  Vector7d q_, dq_, dq_filtered_, tau_J_d_{Vector7d::Zero()};
  double velocity_filter_alpha_{0.3};

  Eigen::Vector3d p_d_, dp_d_, ddp_d_;
  Eigen::Quaterniond R_d_;
  Eigen::Vector3d omega_d_{Eigen::Vector3d::Zero()}, domega_d_{Eigen::Vector3d::Zero()};

  Vector6d f_d_{Vector6d::Zero()};              // desired wrench, set nonzero only in IN_CONTACT
  Vector6d wrench_meas_{Vector6d::Zero()};       // FT sensor, roller-frame, gravity-comp'd
  Vector6d force_error_integral_{Vector6d::Zero()};
  std::mutex wrench_mutex_;

  ContactPhase phase_{FREE_MOTION};
  bool initialization_flag_{true};

  // ---- Subscribers ------------------------------------------------------
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr command_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr config_subscriber_;

  // ---- Methods ------------------------------------------------------------
  void updateJointStates();
  void applyVelocityFilter(double alpha);
  void updateContactPhase();
  Matrix6d computeOmega() const;             // hook: recompute from surface normal if curved
  Vector6d computeOrientationError() const;  // delta_phi, Rodrigues cross-product form
  Vector6d computeFmStar(const Jacobian6x7& J0) const;   // Eq (31)/(32)
  Vector6d computeFsStar(const Jacobian6x7& J0) const;    // Eq (48)
  Vector6d computeFaStar(double dt);                       // PI force loop
  Vector7d calculateHybridTorques(double dt);              // assembles Eq (47)
  Vector7d saturateTorqueRate(const Vector7d& tau_d, const Vector7d& tau_prev, double max_delta) const;

  void wrenchCallback(const geometry_msgs::msg::WrenchStamped::SharedPtr msg);
  void commandCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void configCallback(const std_msgs::msg::String::SharedPtr msg);
};

}  // namespace iitgn_controllers