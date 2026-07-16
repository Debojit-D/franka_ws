#include <iitgn_controllers/hybrid_force_motion_controller_v2.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <algorithm>
#include <cmath>

namespace iitgn_controllers {

// ============================================================================
// Interfaces
// ============================================================================
controller_interface::InterfaceConfiguration
HybridForceMotionController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i)
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
  return config;
}

controller_interface::InterfaceConfiguration
HybridForceMotionController::state_interface_configuration() const
{
  // Same fixed-offset pattern as SpringController:
  //   [0..15]  FrankaCartesianPoseInterface (O_T_EE)
  //   [16..22] joint positions (7)
  //   [23..29] joint velocities (7)
  //   [30+]    FrankaRobotModel (mass matrix, coriolis, gravity, jacobian)
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto& n : franka_cartesian_pose_->get_state_interface_names()) config.names.push_back(n);
  for (int i = 1; i <= num_joints; ++i) config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
  for (int i = 1; i <= num_joints; ++i) config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  for (const auto& n : franka_robot_model_->get_state_interface_names()) config.names.push_back(n);
  return config;
}

// ============================================================================
// update() — mirrors ImpedanceController/SpringController's shape exactly.
// Steps 3.5/3.6 (phase + Omega) are the only structurally new additions
// versus a plain motion controller.
// ============================================================================
controller_interface::return_type
HybridForceMotionController::update(const rclcpp::Time& /*time*/, const rclcpp::Duration& period)
{
  const double dt = std::max(period.seconds(), 1e-6);

  updateJointStates();   // 1: q_, dq_  (+ this is where model_ quantities become fresh, read lazily below)

  double alpha;
  { std::lock_guard<std::mutex> lock(params_mutex_); alpha = velocity_filter_alpha_; }
  applyVelocityFilter(alpha);   // 2

  if (initialization_flag_) {
    auto [ori, pos] = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
    p_d_ = pos; R_d_ = ori; dp_d_.setZero(); ddp_d_.setZero();
    initialization_flag_ = false;
  }

  updateContactPhase();          // 3: decide FREE_MOTION / APPROACHING / IN_CONTACT
  Omega_ = computeOmega();       // 4: Eq (3), from constrained_axes_ + phase_
  Omega_bar_ = Matrix6d::Identity() - Omega_;   // Eq (4)

  Vector7d tau_d = calculateHybridTorques(dt);  // 5: Eq (47)

  tau_d = saturateTorqueRate(tau_d, tau_J_d_, k_delta_tau_max_);   // rate limit
  tau_J_d_ = tau_d;

  for (int i = 0; i < num_joints; ++i) {
    tau_d(i) = std::clamp(tau_d(i), -max_torques[i], max_torques[i]);   // magnitude limit
    command_interfaces_[i].set_value(tau_d(i));
  }
  return controller_interface::return_type::OK;
}

// ============================================================================
// on_init / on_configure / on_activate / on_deactivate
// ============================================================================
CallbackReturn HybridForceMotionController::on_init()
{
  try {
    auto_declare<std::string>("arm_id", "fr3");
    auto_declare<std::string>("wrench_topic", "/ft_sensor/wrench");
    auto_declare<std::string>("command_topic", "/hybrid_command");
    auto_declare<std::string>("config_topic", "/hybrid_command_config");
    auto_declare<std::vector<double>>("k_p_motion", {});   // 6 values
    auto_declare<std::vector<double>>("k_v_motion", {});   // 6 values
    auto_declare<std::vector<double>>("k_v_force", {});    // 6 values
    auto_declare<std::vector<double>>("k_fp", {});         // 6 values
    auto_declare<std::vector<double>>("k_fi", {});         // 6 values
    auto_declare<double>("lambda_damping", 5.0);
    auto_declare<double>("contact_threshold", 0.5);
    auto_declare<double>("contact_release_ratio", 0.3);
    auto_declare<double>("delta_tau_max", 1.0);
    auto_declare<double>("velocity_filter_alpha", 0.3);
    auto_declare<double>("k_vq", 0.2);   // Eq(64)/(66) null-space damping
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init exception: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

namespace {
bool fillDiag6(const std::vector<double>& v, Eigen::Matrix<double,6,6>& M, const char* name,
                rclcpp::Logger logger) {
  if (v.size() != 6) {
    RCLCPP_FATAL(logger, "%s needs exactly 6 elements, got %zu", name, v.size());
    return false;
  }
  M.setZero();
  for (int i = 0; i < 6; ++i) M(i,i) = v[i];
  return true;
}
}  // namespace

CallbackReturn HybridForceMotionController::on_configure(const rclcpp_lifecycle::State&)
{
  try {
    auto node = get_node();
    arm_id_        = node->get_parameter("arm_id").as_string();
    wrench_topic_  = node->get_parameter("wrench_topic").as_string();
    command_topic_ = node->get_parameter("command_topic").as_string();
    config_topic_  = node->get_parameter("config_topic").as_string();

    {
      std::lock_guard<std::mutex> lock(params_mutex_);
      auto logger = node->get_logger();
      if (!fillDiag6(node->get_parameter("k_p_motion").as_double_array(), k_p_motion_, "k_p_motion", logger))
        return CallbackReturn::FAILURE;
      if (!fillDiag6(node->get_parameter("k_v_motion").as_double_array(), k_v_motion_, "k_v_motion", logger))
        return CallbackReturn::FAILURE;
      if (!fillDiag6(node->get_parameter("k_v_force").as_double_array(), k_v_force_, "k_v_force", logger))
        return CallbackReturn::FAILURE;
      if (!fillDiag6(node->get_parameter("k_fp").as_double_array(), k_fp_, "k_fp", logger))
        return CallbackReturn::FAILURE;
      if (!fillDiag6(node->get_parameter("k_fi").as_double_array(), k_fi_, "k_fi", logger))
        return CallbackReturn::FAILURE;

      lambda_damping_        = node->get_parameter("lambda_damping").as_double();
      contact_threshold_     = node->get_parameter("contact_threshold").as_double();
      contact_release_ratio_ = node->get_parameter("contact_release_ratio").as_double();
      k_delta_tau_max_       = node->get_parameter("delta_tau_max").as_double();
      velocity_filter_alpha_ = std::clamp(node->get_parameter("velocity_filter_alpha").as_double(), 0.0, 1.0);
      k_vq_                  = node->get_parameter("k_vq").as_double();
    }

    franka_cartesian_pose_ = std::make_unique<franka_semantic_components::FrankaCartesianPoseInterface>(
        franka_semantic_components::FrankaCartesianPoseInterface("", false));
    franka_robot_model_ = std::make_unique<franka_semantic_components::FrankaRobotModel>(
        franka_semantic_components::FrankaRobotModel(
            arm_id_ + "/" + k_robot_model_interface_name,
            arm_id_ + "/" + k_robot_state_interface_name));

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    wrench_subscriber_ = node->create_subscription<geometry_msgs::msg::WrenchStamped>(
        wrench_topic_, qos, std::bind(&HybridForceMotionController::wrenchCallback, this, std::placeholders::_1));
    command_subscriber_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        command_topic_, qos, std::bind(&HybridForceMotionController::commandCallback, this, std::placeholders::_1));
    config_subscriber_ = node->create_subscription<std_msgs::msg::String>(
        config_topic_, rclcpp::QoS(10), std::bind(&HybridForceMotionController::configCallback, this, std::placeholders::_1));

    parameter_callback_handle_ = node->add_on_set_parameters_callback(
        std::bind(&HybridForceMotionController::parametersCallback, this, std::placeholders::_1));

    RCLCPP_INFO(node->get_logger(), "HybridForceMotionController configured. wrench_topic=%s",
                wrench_topic_.c_str());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_configure exception: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn HybridForceMotionController::on_activate(const rclcpp_lifecycle::State&)
{
  franka_cartesian_pose_->assign_loaned_state_interfaces(state_interfaces_);
  franka_robot_model_->assign_loaned_state_interfaces(state_interfaces_);
  initialization_flag_ = true;
  tau_J_d_.setZero();
  dq_filtered_.setZero();
  force_error_integral_.setZero();
  phase_ = FREE_MOTION;
  f_d_.setZero();
  return CallbackReturn::SUCCESS;
}

CallbackReturn HybridForceMotionController::on_deactivate(const rclcpp_lifecycle::State&)
{
  franka_cartesian_pose_->release_interfaces();
  franka_robot_model_->release_interfaces();
  return CallbackReturn::SUCCESS;
}

// ============================================================================
// State update
// ============================================================================
void HybridForceMotionController::updateJointStates()
{
  constexpr int kPoseOffset = 16, kVelOffset = 23;
  for (int i = 0; i < num_joints; ++i) {
    q_(i)  = state_interfaces_.at(kPoseOffset + i).get_value();
    dq_(i) = state_interfaces_.at(kVelOffset + i).get_value();
  }
  // NOTE: no explicit model_->update() call — FrankaRobotModel reads directly
  // off the assigned state interfaces each time getMassMatrix()/getCoriolis...
  // etc. are called below, so it is always current with q_,dq_ as of this cycle.
}

void HybridForceMotionController::applyVelocityFilter(double alpha)
{
  alpha = std::clamp(alpha, 0.0, 1.0);
  dq_filtered_ = (1.0 - alpha) * dq_filtered_ + alpha * dq_;
}

// ============================================================================
// Contact-phase state machine
// ============================================================================
void HybridForceMotionController::updateContactPhase()
{
  double f_normal;
  { std::lock_guard<std::mutex> lock(wrench_mutex_); f_normal = wrench_meas_(2); }

  double threshold, release_ratio;
  { std::lock_guard<std::mutex> lock(params_mutex_); threshold = contact_threshold_; release_ratio = contact_release_ratio_; }

  switch (phase_) {
    case FREE_MOTION:
      // Hook: transition to APPROACHING_SURFACE based on planned trajectory
      // proximity to the known/estimated surface height. Left to caller via
      // configCallback("approach") or your task-sequencing node.
      break;
    case APPROACHING_SURFACE:
      f_d_.setZero();   // CRITICAL: no force setpoint pre-contact -> Eq(47) with
                         // f_d_=0 reduces the Fa* branch to correcting toward zero,
                         // and since Omega_bar*Fa* under f_d=0,f_meas~0 is ~0, the
                         // constrained direction is governed purely by Lambda0*
                         // Omega_bar*Fs* -> exactly Eq (48).
      if (std::abs(f_normal) > threshold) {
        phase_ = IN_CONTACT;
        force_error_integral_.setZero();
      }
      break;
    case IN_CONTACT:
      if (std::abs(f_normal) < release_ratio * threshold) {
        phase_ = APPROACHING_SURFACE;
      }
      break;
  }
}

Matrix6d HybridForceMotionController::computeOmega() const
{
  // Eq (3): Omega = diag(Sigma_f, Sigma_tau) in task frame R_f (assumed ==
  // base frame here, i.e. S_f = I). For a curved surface, replace this with
  // Omega = S_f^T * diag(constrained_axes) * S_f using the current surface
  // normal for S_f (Section II similarity transform).
  Matrix6d Omega = Matrix6d::Identity();
  if (phase_ == APPROACHING_SURFACE || phase_ == IN_CONTACT) {
    for (int i = 0; i < 6; ++i) if (constrained_axes_[i]) Omega(i,i) = 0.0;
  }
  return Omega;
}

// ============================================================================
// Orientation error — Rodrigues cross-product form
// ============================================================================
Vector6d HybridForceMotionController::computeOrientationError() const
{
  auto [ori, pos] = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
  Eigen::Quaterniond q_d = R_d_;
  if (ori.coeffs().dot(q_d.coeffs()) < 0.0) q_d.coeffs() = -q_d.coeffs();
  Eigen::Matrix3d R = ori.toRotationMatrix();
  Eigen::Matrix3d Rd = q_d.toRotationMatrix();
  Vector6d err = Vector6d::Zero();
  err.tail<3>() = 0.5 * (R.col(0).cross(Rd.col(0)) + R.col(1).cross(Rd.col(1)) + R.col(2).cross(Rd.col(2)));
  return err;
}

// ============================================================================
// Fm*, Fs*, Fa*
// ============================================================================
Vector6d HybridForceMotionController::computeFmStar(const Jacobian6x7& J0) const
{
  auto [ori, pos] = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
  Vector6d cart_vel = J0 * dq_filtered_;
  Eigen::Vector3d dp = cart_vel.head<3>();
  Eigen::Vector3d omega_meas = cart_vel.tail<3>();

  Vector6d Fm = Vector6d::Zero();
  Matrix6d kp, kv;
  { std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); kp = k_p_motion_; kv = k_v_motion_; }

  Fm.head<3>() = -kv.block<3,3>(0,0) * (dp - dp_d_) - kp.block<3,3>(0,0) * (pos - p_d_) + ddp_d_;

  Vector6d err = computeOrientationError();
  Fm.tail<3>() = -kv.block<3,3>(3,3) * (omega_meas - omega_d_) - kp.block<3,3>(3,3) * err.tail<3>() + domega_d_;
  return Fm;
}

Vector6d HybridForceMotionController::computeFsStar(const Jacobian6x7& J0) const
{
  Vector6d cart_vel = J0 * dq_filtered_;
  Matrix6d kvf;
  { std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); kvf = k_v_force_; }
  return -kvf * cart_vel;   // Eq (48): pure damping, no position term
}

Vector6d HybridForceMotionController::computeFaStar(double dt)
{
  Vector6d wrench;
  { std::lock_guard<std::mutex> lock(wrench_mutex_); wrench = wrench_meas_; }
  Vector6d f_d;
  f_d = f_d_;   // already zeroed pre-contact by updateContactPhase()

  Vector6d error = f_d - wrench;
  force_error_integral_ += error * dt;
  force_error_integral_ = force_error_integral_.cwiseMax(-10.0).cwiseMin(10.0);   // anti-windup

  Matrix6d kfp, kfi;
  { std::lock_guard<std::mutex> lock(params_mutex_); kfp = k_fp_; kfi = k_fi_; }
  return kfp * error + kfi * force_error_integral_;
}

// ============================================================================
// Eq (66): F_rs = k_vq * x_dot — uniform damping, NOT routed through
// Omega/Omega_bar (damps all of x_dot regardless of motion/force split).
// ============================================================================
Vector6d HybridForceMotionController::computeFrsStar(const Jacobian6x7& J0) const
{
  double k_vq;
  { std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); k_vq = k_vq_; }
  Vector6d x_dot = J0 * dq_filtered_;
  return k_vq * x_dot;
}

// ============================================================================
// Eq (64): Gamma_s = -k_vq * A(q) * q_dot — raw joint-space damping,
// A-weighted (NOT a plain -k*q_dot). The A-weighting is what makes the
// Eq(65)-(66) cancellation exact: without it, F_rs would not fully cancel
// Gamma_s's task-space leakage. Added OUTSIDE the J0^T[...] bracket, no
// explicit null-space projector needed at runtime (Section VII practical
// note) — the F_rs term inside the bracket does that job implicitly.
// ============================================================================
Vector7d HybridForceMotionController::computeGammaS(const Matrix7d& A) const
{
  double k_vq;
  { std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); k_vq = k_vq_; }
  return -k_vq * A * dq_filtered_;
}

// ============================================================================
// Eq (69) assembly:
//   Gamma = J0^T[ Lambda_r0(Omega*Fm* + Omega_bar*Fs* + F_rs) + Omega_bar*Fa* ]
//           + Gamma_s + b_tilde_r0 + g
// Diff from Eq(47): F_rs added inside the bracket (unrouted by Omega), and
// Gamma_s added outside the bracket. Everything else — Lambda_r0's formula,
// J0, b_tilde_r0, g — is algebraically identical to the Eq(47) code, since
// J0 was already the rectangular (redundant) basic Jacobian throughout.
// Self-consistency checks (verify by inspection): k_vq=0 -> Gamma_s=0,
// F_rs=0, collapses exactly to Eq(47); n=m (square J0) -> Lambda_r0=Lambda_0,
// same reduction Section VII proved algebraically.
// ============================================================================
Vector7d HybridForceMotionController::calculateHybridTorques(double dt)
{
  std::array<double, 42> J0_arr = franka_robot_model_->getZeroJacobian(franka::Frame::kEndEffector);
  Eigen::Map<Jacobian6x7> J0(J0_arr.data());

  std::array<double, 49> A_arr = franka_robot_model_->getMassMatrix();
  Eigen::Map<Matrix7d> A(A_arr.data());
  Matrix7d A_inv = A.inverse();

  std::array<double, 7> coriolis_arr = franka_robot_model_->getCoriolisForceVector();
  Eigen::Map<Vector7d> b(coriolis_arr.data());
  std::array<double, 7> gravity_arr = franka_robot_model_->getGravityForceVector();
  Eigen::Map<Vector7d> g(gravity_arr.data());
  // b used here in place of b_tilde_r0 — same J0_dot-unavailable approximation
  // already flagged for Eq(47); unchanged by the redundancy extension.

  double lambda;
  { std::lock_guard<std::mutex> lock(params_mutex_); lambda = lambda_damping_; }
  Matrix6d JAJt = J0 * A_inv * J0.transpose();
  Matrix6d Lambda_r0 = (JAJt + lambda * Matrix6d::Identity()).inverse();   // Eq(52)-form, damped (Section VIII)

  Vector6d Fm_star  = computeFmStar(J0);
  Vector6d Fs_star  = computeFsStar(J0);
  Vector6d Fa_star  = computeFaStar(dt);
  Vector6d Frs_star = computeFrsStar(J0);          // NEW: Eq(66)

  Vector6d F = Lambda_r0 * (Omega_ * Fm_star + Omega_bar_ * Fs_star + Frs_star)   // Eq(69) bracket
             + Omega_bar_ * Fa_star;

  Vector7d Gamma_s = computeGammaS(A);              // NEW: Eq(64)

  return J0.transpose() * F + Gamma_s + b + g;      // Eq(69) full assembly
}

Vector7d HybridForceMotionController::saturateTorqueRate(
    const Vector7d& tau_d, const Vector7d& tau_prev, double max_delta) const
{
  Vector7d out;
  for (int i = 0; i < num_joints; ++i) {
    double diff = tau_d(i) - tau_prev(i);
    out(i) = tau_prev(i) + std::clamp(diff, -max_delta, max_delta);
  }
  return out;
}

// ============================================================================
// Callbacks
// ============================================================================
void HybridForceMotionController::wrenchCallback(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
{
  if (!msg) return;
  std::lock_guard<std::mutex> lock(wrench_mutex_);
  wrench_meas_(0) = msg->wrench.force.x;
  wrench_meas_(1) = msg->wrench.force.y;
  wrench_meas_(2) = msg->wrench.force.z;
  wrench_meas_(3) = msg->wrench.torque.x;
  wrench_meas_(4) = msg->wrench.torque.y;
  wrench_meas_(5) = msg->wrench.torque.z;
  // Tool-weight gravity compensation and sensor->contact-frame rotation must
  // be applied upstream (or here) before this point — same requirement
  // discussed for the sensor throughout Sections IV/V's practical notes.
}

void HybridForceMotionController::commandCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!msg) return;
  p_d_ = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
  R_d_ = Eigen::Quaterniond(msg->pose.orientation.w, msg->pose.orientation.x,
                             msg->pose.orientation.y, msg->pose.orientation.z);
  R_d_.normalize();
}

void HybridForceMotionController::configCallback(const std_msgs::msg::String::SharedPtr msg)
{
  if (!msg) return;
  const std::string cmd = msg->data;
  if (cmd == "approach") {
    if (phase_ == FREE_MOTION) phase_ = APPROACHING_SURFACE;
    return;
  }
  if (cmd == "retract") {
    phase_ = FREE_MOTION;
    return;
  }
  if (cmd.rfind("force_z:", 0) == 0) {
    try {
      double fz = std::stod(cmd.substr(8));
      f_d_(2) = fz;   // only meaningful once IN_CONTACT; overwritten to 0 otherwise
    } catch (...) {}
    return;
  }
  RCLCPP_WARN(get_node()->get_logger(), "Unknown config command: %s", cmd.c_str());
}

// ============================================================================
// Runtime parameter callback
// ============================================================================
rcl_interfaces::msg::SetParametersResult
HybridForceMotionController::parametersCallback(const std::vector<rclcpp::Parameter>& parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  std::lock_guard<std::mutex> lock(params_mutex_);
  auto logger = get_node()->get_logger();

  for (const auto& p : parameters) {
    const std::string& name = p.get_name();
    if      (name == "k_p_motion")   { if (!fillDiag6(p.as_double_array(), k_p_motion_, "k_p_motion", logger)) result.successful = false; }
    else if (name == "k_v_motion")   { if (!fillDiag6(p.as_double_array(), k_v_motion_, "k_v_motion", logger)) result.successful = false; }
    else if (name == "k_v_force")    { if (!fillDiag6(p.as_double_array(), k_v_force_,  "k_v_force",  logger)) result.successful = false; }
    else if (name == "k_fp")         { if (!fillDiag6(p.as_double_array(), k_fp_,       "k_fp",       logger)) result.successful = false; }
    else if (name == "k_fi")         { if (!fillDiag6(p.as_double_array(), k_fi_,       "k_fi",       logger)) result.successful = false; }
    else if (name == "lambda_damping")    lambda_damping_ = p.as_double();
    else if (name == "contact_threshold") contact_threshold_ = p.as_double();
    else if (name == "delta_tau_max")     k_delta_tau_max_ = std::max(0.1, p.as_double());
    else if (name == "velocity_filter_alpha") velocity_filter_alpha_ = std::clamp(p.as_double(), 0.0, 1.0);
    else if (name == "k_vq")                  k_vq_ = p.as_double();
  }
  return result;
}

}  // namespace iitgn_controllers

PLUGINLIB_EXPORT_CLASS(iitgn_controllers::HybridForceMotionController,
                       controller_interface::ControllerInterface)