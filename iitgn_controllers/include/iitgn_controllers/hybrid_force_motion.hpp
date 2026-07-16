#ifndef MY_NAMESPACE__HYBRID_FORCE_MOTION_CONTROLLER_HPP_
#define MY_NAMESPACE__HYBRID_FORCE_MOTION_CONTROLLER_HPP_

#include <array>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "franka_semantic_components/franka_cartesian_pose_interface.hpp"
#include "franka_semantic_components/franka_robot_model.hpp"
#include "franka_semantic_components/franka_robot_state.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace iitgn_controllers {

// ---------------------------------------------------------------------
// Fixed-size type aliases used throughout the controller.
// n = 7 joints (Franka FR3), m = 6 task-space DOF.
// ---------------------------------------------------------------------
using Vector6d      = Eigen::Matrix<double, 6, 1>;
using Vector7d       = Eigen::Matrix<double, 7, 1>;
using Matrix6d      = Eigen::Matrix<double, 6, 6>;
using Matrix7d      = Eigen::Matrix<double, 7, 7>;
using Jacobian6x7   = Eigen::Matrix<double, 6, 7>;

class HybridForceMotionController : public controller_interface::ControllerInterface {
public:
  HybridForceMotionController() = default;

  // -----------------------------------------------------------------
  // Lifecycle / controller_interface overrides
  // -----------------------------------------------------------------
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  // -----------------------------------------------------------------
  // Contact phase state machine (two-state, per project decision:
  // IMPACT_BLEND removed — direct threshold + debounce transition)
  // -----------------------------------------------------------------
  enum ContactPhase { FREE_MOTION, APPROACHING_SURFACE, IN_CONTACT };

  // -----------------------------------------------------------------
  // Per-cycle pipeline helpers
  // -----------------------------------------------------------------
  void updateJointStates();
  void applyVelocityFilter(double alpha);
  void updateKinematicsCache();          // caches J0_
  void updateExternalWrench();           // reads O_F_ext_hat_K, filters into wrench_filtered_
  void updateContactPhase(double dt);    // advances phase_, handles debounce/timeout

  double computeNormalForce() const;     // f_n = n^T * F, from wrench_filtered_
  double computeNormalVelocity() const;  // n^T * (J0_ * dq_filtered_).head<3>()

  Matrix6d computeOmega() const;         // selection matrix from constrained_axes_ + phase_
  Vector6d computeOrientationError() const;  // delta_phi via Rodrigues cross-product form

  // Eq (31) motion control force
  Vector6d computeFmStar(const Jacobian6x7& J0) const;
  // Eq (48)-style pre-contact damping force
  Vector6d computeFsStar(const Jacobian6x7& J0) const;
  // Eq (46b) PI active force control (mutates force_error_integral_, so non-const)
  Vector6d computeFaStar(double dt);
  // Eq (64) A-weighted null-space joint damping (Gamma_s)
  Vector6d computeFrsStar(const Jacobian6x7& J0) const;
  // Eq (66)-style task-space compensation term: F_rs = k_vq * x_dot
  Vector7d computeTauS(const Matrix7d& A) const;

  // -----------------------------------------------------------------
  // NOT YET IMPLEMENTED — declared here so update() has a contract to
  // call against. These are the pieces flagged missing in review:
  //   - calculateHybridTorques: Eq (47)/(69) assembly. Combines
  //     computeFmStar/computeFsStar/computeFaStar/computeTauS with
  //     J0_, Lambda_0 (or its damped form), and b_tilde_0 + g pulled
  //     from franka_robot_model_.
  //   - computeLambda0: [J0*A^-1*J0^T (+ lambda_*I)]^-1, per Section
  //     VIII's damped pseudo-inverse discussion. lambda_ is currently
  //     read as a parameter and otherwise unused.
  //   - saturateTorqueRate: per-cycle |delta_tau| <= k_delta_tau_max_
  //     rate limiter between tau_prev and tau_target.
  // -----------------------------------------------------------------
  Vector7d calculateHybridTorques(double dt);
  Matrix6d computeLambda0(const Jacobian6x7& J0, const Matrix7d& A) const;
  static Vector7d saturateTorqueRate(const Vector7d& tau_target, const Vector7d& tau_prev,
                                      double delta_tau_max);

  // -----------------------------------------------------------------
  // ROS callbacks
  // -----------------------------------------------------------------
  void commandCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void configCallback(const std_msgs::msg::String::SharedPtr msg);
  rcl_interfaces::msg::SetParametersResult parametersCallback(
      const std::vector<rclcpp::Parameter>& parameters);

  // -----------------------------------------------------------------
  // Small static validation / utility helpers used in on_configure()
  // and the real-time loop.
  // -----------------------------------------------------------------
  static bool fillDiag6(const std::vector<double>& values, Matrix6d& out,
                         const std::string& param_name, const rclcpp::Logger& logger);
  static bool diagNonNegative(const Matrix6d& m);
  static bool allFinite6(const Vector6d& v);
  static bool allFinite(const Vector7d& v);

  // -----------------------------------------------------------------
  // Constants
  // -----------------------------------------------------------------
  static constexpr int num_joints = 7;
  static constexpr char k_robot_model_interface_name[] = "robot_model";
  static constexpr char k_robot_state_interface_name[] = "robot_state";

  // -----------------------------------------------------------------
  // Parameters (set in on_configure(), guarded by params_mutex_ since
  // parametersCallback() can update a subset of these live)
  // -----------------------------------------------------------------
  std::string arm_id_;
  std::string command_topic_;
  std::string config_topic_;

  Matrix6d k_p_motion_ = Matrix6d::Zero();
  Matrix6d k_v_motion_ = Matrix6d::Zero();
  Matrix6d k_v_force_  = Matrix6d::Zero();
  Matrix6d k_fp_       = Matrix6d::Zero();
  Matrix6d k_fi_       = Matrix6d::Zero();

  double lambda_ = 5.0;   // Lambda_0 damping term (Section VIII), consumed by computeLambda0()

  double contact_threshold_     = 0.5;
  double contact_release_ratio_ = 0.3;
  double contact_debounce_time_ = 0.03;
  double release_debounce_time_ = 0.03;
  double approach_timeout_      = 5.0;

  double k_delta_tau_max_       = 1.0;
  double velocity_filter_alpha_ = 0.1;
  double wrench_filter_alpha_   = 0.2;
  double k_vq_                  = 0.2;

  Eigen::Vector3d max_force_error_    = Eigen::Vector3d::Constant(30.0);
  Eigen::Vector3d max_torque_error_   = Eigen::Vector3d::Constant(5.0);
  Eigen::Vector3d max_force_I_error_  = Eigen::Vector3d::Constant(50.0);
  Eigen::Vector3d max_torque_I_error_ = Eigen::Vector3d::Constant(5.0);

  Eigen::Vector3d surface_normal_ = Eigen::Vector3d(0.0, 0.0, 1.0);
  Eigen::Vector3d workspace_min_  = Eigen::Vector3d(-0.75, -0.75, 0.02);
  Eigen::Vector3d workspace_max_  = Eigen::Vector3d(0.75, 0.75, 1.20);

  // Hard per-joint effort limits used in the final saturation clamp in
  // update(). Was referenced but never declared/populated in the
  // reviewed .cpp — added here as a proper declared+validated param.
  std::array<double, num_joints> max_torques_{87, 87, 87, 87, 12, 12, 12};

  // Which of the 6 task-space axes are force-constrained (true) vs.
  // motion-controlled (false) once in APPROACHING_SURFACE/IN_CONTACT.
  // Order: [fx, fy, fz, tx, ty, tz]. Was referenced but never declared
  // in the reviewed .cpp.
  std::array<bool, 6> constrained_axes_{false, false, true, false, false, false};

  mutable std::mutex params_mutex_;
  mutable std::mutex wrench_mutex_;
  mutable std::mutex setpoint_mutex_;

  // -----------------------------------------------------------------
  // Semantic components
  // -----------------------------------------------------------------
  std::unique_ptr<franka_semantic_components::FrankaCartesianPoseInterface> franka_cartesian_pose_;
  std::unique_ptr<franka_semantic_components::FrankaRobotModel> franka_robot_model_;
  std::unique_ptr<franka_semantic_components::FrankaRobotState> franka_robot_state_;

  // -----------------------------------------------------------------
  // ROS interfaces
  // -----------------------------------------------------------------
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr command_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr config_subscriber_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;

  // -----------------------------------------------------------------
  // Kinematic / dynamic state, updated every cycle in update()
  // -----------------------------------------------------------------
  Vector7d q_             = Vector7d::Zero();
  Vector7d dq_            = Vector7d::Zero();
  Vector7d dq_filtered_   = Vector7d::Zero();
  Jacobian6x7 J0_         = Jacobian6x7::Zero();

  // Desired Cartesian trajectory (snapped to current pose on activation
  // via initialization_flag_)
  Eigen::Vector3d p_d_      = Eigen::Vector3d::Zero();
  Eigen::Quaterniond R_d_   = Eigen::Quaterniond::Identity();
  Eigen::Vector3d dp_d_     = Eigen::Vector3d::Zero();
  Eigen::Vector3d ddp_d_    = Eigen::Vector3d::Zero();
  Eigen::Vector3d omega_d_  = Eigen::Vector3d::Zero();
  Eigen::Vector3d domega_d_ = Eigen::Vector3d::Zero();
  bool initialization_flag_ = true;

  // Torque command state
  Vector7d tau_J_d_       = Vector7d::Zero();  // last commanded torque (rate-limit reference)
  Vector7d tau_last_safe_ = Vector7d::Zero();  // fallback for the non-finite-output safety gate

  // Force control state
  Vector6d force_error_integral_ = Vector6d::Zero();  // Eq (46b) PI integral state

  // Contact-phase state machine
  ContactPhase phase_ = FREE_MOTION;
  double contact_debounce_elapsed_ = 0.0;
  double release_debounce_elapsed_ = 0.0;
  double approach_elapsed_         = 0.0;

  // Force setpoint / measurement storage
  Vector6d f_d_             = Vector6d::Zero();
  Vector6d wrench_meas_     = Vector6d::Zero();
  Vector6d wrench_filtered_ = Vector6d::Zero();
  bool wrench_received_once_ = false;

  // Selection matrices, recomputed each cycle in update()
  Matrix6d Omega_     = Matrix6d::Identity();
  Matrix6d Omega_bar_ = Matrix6d::Zero();
};

}  // namespace iitgn_controllers

#endif  // MY_NAMESPACE__HYBRID_FORCE_MOTION_CONTROLLER_HPP_
