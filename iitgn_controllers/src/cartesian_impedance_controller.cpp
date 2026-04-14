#include <iitgn_controllers/cartesian_impedance_controller.hpp>

#include <pluginlib/class_list_macros.hpp>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <exception>
#include <string>

namespace iitgn_controllers {

// ============================================================================
// Interface configuration
// ============================================================================

controller_interface::InterfaceConfiguration
SpringController::command_interface_configuration() const
{
  // Effort (torque) command interfaces for all 7 joints.
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
SpringController::state_interface_configuration() const
{
  // State interface layout — order is fixed, must match offsets in updateJointStates():
  //   [0  .. 15] : FrankaCartesianPoseInterface  (O_T_EE, 4x4 col-major = 16 values)
  //   [16 .. 22] : joint positions  (7)
  //   [23 .. 29] : joint velocities (7)
  //   [30 .. ?? ] : FrankaRobotModel (Jacobian, mass, Coriolis, ...)
  //   [last]     : robot_time
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto& name : franka_cartesian_pose_->get_state_interface_names()) {
    config.names.push_back(name);
  }
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
  }
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  }
  for (const auto& name : franka_robot_model_->get_state_interface_names()) {
    config.names.push_back(name);
  }
  config.names.push_back(arm_id_ + "/robot_time");

  return config;
}

// ============================================================================
// update() — 1 kHz real-time loop
// ============================================================================

controller_interface::return_type
SpringController::update(const rclcpp::Time& /*time*/,
                                     const rclcpp::Duration& period)
{
  // 1) Time bookkeeping
  const double dt    = std::max(period.seconds(), 1e-6);
  elapsed_time_step_ = dt;
  elapsed_time_     += dt;

  // 2) Read joint states
  updateJointStates();

  // 3) Apply velocity filter (same as ImpedanceController)
  applyVelocityFilter(velocity_filter_alpha_);

  // 4) One-time init: latch EE pose on first call
  if (initialization_flag_) {
    std::tie(initial_orientation_, initial_position_) =
        franka_cartesian_pose_->getCurrentOrientationAndTranslation();

    position_d_target_    = initial_position_;
    orientation_d_target_ = initial_orientation_;
    position_d_           = initial_position_;
    orientation_d_        = initial_orientation_;

    trajectory_start_position_    = initial_position_;
    trajectory_start_orientation_ = initial_orientation_;

    external_position_target_    = initial_position_;
    external_orientation_target_ = initial_orientation_;

    initial_q_          = q_;
    initial_robot_time_ = state_interfaces_.back().get_value();
    initialization_flag_ = false;
  } else {
    robot_time_ = state_interfaces_.back().get_value();
  }

  // 5) Calculate desired Cartesian trajectory for this cycle
  calculateDesiredCartesianTrajectory();

  // 6) Smooth filter: slide desired pose toward target
  position_d_    = filter_gain_ * position_d_target_ + (1.0 - filter_gain_) * position_d_;
  orientation_d_ = orientation_d_.slerp(filter_gain_, orientation_d_target_);

  // 7) Compute Cartesian impedance torques
  Vector7d tau_d = calculateCartesianImpedanceTorques();

  // 8) Rate-limit torque change for safety
  tau_d    = saturateTorqueRate(tau_d, tau_J_d_);
  tau_J_d_ = tau_d;

  // 9) Clamp to hardware torque limits and write to interfaces
  for (int i = 0; i < num_joints; ++i) {
    tau_d(i) = std::clamp(tau_d(i), -max_torques[i], max_torques[i]);
    command_interfaces_[i].set_value(tau_d(i));
  }

  return controller_interface::return_type::OK;
}

// ============================================================================
// on_init()
// ============================================================================

CallbackReturn SpringController::on_init()
{
  try {
    auto_declare<std::string>("arm_id", "fr3");

    // Cartesian stiffness [tx, ty, tz, rx, ry, rz]
    auto_declare<std::vector<double>>("cartesian_stiffness",
                                     {200.0, 200.0, 200.0, 20.0, 20.0, 20.0});
    // Cartesian damping [tx, ty, tz, rx, ry, rz] — D = 2*sqrt(K) critically damped
    auto_declare<std::vector<double>>("cartesian_damping",
                                     {28.28, 28.28, 28.28, 8.94, 8.94, 8.94});

    auto_declare<double>("nullspace_stiffness", 0.5);
    auto_declare<std::vector<double>>("q_d_nullspace",
                                     {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785});

    auto_declare<double>("filter_gain", 0.005);
    auto_declare<double>("velocity_filter_alpha", 0.1);

    auto_declare<std::string>("impedance_mode", "position_impedance");
    auto_declare<double>("compliance_factor", 0.5);
    auto_declare<double>("trajectory_duration", 5.0);

    auto_declare<std::string>("command_topic", "/spring_command");
    auto_declare<std::string>("cmd_topic", "/NS_1/joint_velocity_controller/commands");

    RCLCPP_INFO(get_node()->get_logger(), "SpringController initialized.");
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during on_init: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

// ============================================================================
// on_configure()
// ============================================================================

CallbackReturn SpringController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/)
{
  try {
    auto node = get_node();

    // ---- Read parameters ---------------------------------------------------
    arm_id_                = node->get_parameter("arm_id").as_string();
    nullspace_stiffness_   = node->get_parameter("nullspace_stiffness").as_double();
    filter_gain_           = node->get_parameter("filter_gain").as_double();
    velocity_filter_alpha_ = std::clamp(
        node->get_parameter("velocity_filter_alpha").as_double(), 0.0, 1.0);
    compliance_factor_   = node->get_parameter("compliance_factor").as_double();
    trajectory_duration_ = node->get_parameter("trajectory_duration").as_double();
    command_topic_       = node->get_parameter("command_topic").as_string();
    cmd_topic_           = node->get_parameter("cmd_topic").as_string();

    // ---- Mode parsing (mirrors ImpedanceController) ------------------------
    const std::string mode_str = node->get_parameter("impedance_mode").as_string();
    if (mode_str == "position_impedance") {
      impedance_mode_ = POSITION_IMPEDANCE;
    } else if (mode_str == "trajectory_impedance") {
      impedance_mode_ = TRAJECTORY_IMPEDANCE;
    } else if (mode_str == "compliant_motion") {
      impedance_mode_ = COMPLIANT_MOTION;
    } else {
      RCLCPP_WARN(node->get_logger(),
                  "Unknown impedance_mode='%s', defaulting to position_impedance",
                  mode_str.c_str());
      impedance_mode_ = POSITION_IMPEDANCE;
    }

    // ---- Cartesian stiffness (diagonal 6x6) --------------------------------
    auto k_cart = node->get_parameter("cartesian_stiffness").as_double_array();
    if (k_cart.size() != 6) {
      RCLCPP_FATAL(node->get_logger(),
                   "cartesian_stiffness must have 6 elements, got %zu", k_cart.size());
      return CallbackReturn::FAILURE;
    }
    cartesian_stiffness_.setZero();
    for (int i = 0; i < 6; ++i) { cartesian_stiffness_(i, i) = k_cart[i]; }

    // ---- Cartesian damping (diagonal 6x6) ----------------------------------
    auto d_cart = node->get_parameter("cartesian_damping").as_double_array();
    if (d_cart.size() != 6) {
      RCLCPP_FATAL(node->get_logger(),
                   "cartesian_damping must have 6 elements, got %zu", d_cart.size());
      return CallbackReturn::FAILURE;
    }
    cartesian_damping_.setZero();
    for (int i = 0; i < 6; ++i) { cartesian_damping_(i, i) = d_cart[i]; }

    // ---- Nullspace desired joint config ------------------------------------
    auto q_ns = node->get_parameter("q_d_nullspace").as_double_array();
    if (q_ns.size() != static_cast<size_t>(num_joints)) {
      RCLCPP_FATAL(node->get_logger(),
                   "q_d_nullspace must have %d elements, got %zu", num_joints, q_ns.size());
      return CallbackReturn::FAILURE;
    }
    for (int i = 0; i < num_joints; ++i) { q_d_nullspace_(i) = q_ns[i]; }

    // ---- Construct Franka semantic components ------------------------------
    // arm_id_ acts as arm_prefix here (no trailing underscore needed —
    // FrankaCartesianPoseInterface adds it internally when non-empty)
    franka_cartesian_pose_ =
        std::make_unique<franka_semantic_components::FrankaCartesianPoseInterface>(
            franka_semantic_components::FrankaCartesianPoseInterface(
                "", false));

    franka_robot_model_ =
        std::make_unique<franka_semantic_components::FrankaRobotModel>(
            franka_semantic_components::FrankaRobotModel(
                arm_id_ + "/" + k_robot_model_interface_name,
                arm_id_ + "/" + k_robot_state_interface_name));

    // ---- QoS for streaming topics ------------------------------------------
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    // ---- Subscriber 1: Cartesian pose commands -----------------------------
    command_subscriber_ =
        node->create_subscription<geometry_msgs::msg::PoseStamped>(
            command_topic_, qos,
            std::bind(&SpringController::commandCallback,
                      this, std::placeholders::_1));

    // ---- Subscriber 2: Joint-space commands --------------------------------
    joint_command_subscriber_ =
        node->create_subscription<sensor_msgs::msg::JointState>(
            command_topic_ + "_joint", qos,
            std::bind(&SpringController::jointCommandCallback,
                      this, std::placeholders::_1));

    // ---- Subscriber 3: Runtime config --------------------------------------
    impedance_config_subscriber_ =
        node->create_subscription<std_msgs::msg::String>(
            command_topic_ + "_config", rclcpp::QoS(10),
            std::bind(&SpringController::impedanceConfigCallback,
                      this, std::placeholders::_1));

    // ---- Subscriber 4: Float64MultiArray joint velocities ------------------
    // Same topic and message type as joint_velocity_controller / impedance_controller.
    vel_cmd_subscriber_ =
        node->create_subscription<std_msgs::msg::Float64MultiArray>(
            cmd_topic_, qos,
            std::bind(&SpringController::cartesianVelCmdCallback,
                      this, std::placeholders::_1));

    RCLCPP_INFO(node->get_logger(), "SpringController configured.");
    RCLCPP_INFO(node->get_logger(), "  arm_id            : %s", arm_id_.c_str());
    RCLCPP_INFO(node->get_logger(), "  impedance_mode    : %s", mode_str.c_str());
    RCLCPP_INFO(node->get_logger(), "  command_topic     : %s", command_topic_.c_str());
    RCLCPP_INFO(node->get_logger(), "  cmd_topic         : %s", cmd_topic_.c_str());
    RCLCPP_INFO(node->get_logger(), "  filter_gain       : %.4f", filter_gain_);
    RCLCPP_INFO(node->get_logger(), "  vel_filter_alpha  : %.3f", velocity_filter_alpha_);
    RCLCPP_INFO(node->get_logger(), "  nullspace_k       : %.3f", nullspace_stiffness_);

  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during on_configure: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

// ============================================================================
// on_activate()
// ============================================================================

CallbackReturn SpringController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/)
{
  franka_cartesian_pose_->assign_loaned_state_interfaces(state_interfaces_);
  franka_robot_model_->assign_loaned_state_interfaces(state_interfaces_);

  initialization_flag_     = true;
  elapsed_time_            = 0.0;
  elapsed_time_step_       = 0.0;
  tau_J_d_.setZero();
  dq_filtered_.setZero();
  dq_cmd_.setZero();
  new_command_received_    = false;
  external_command_active_ = false;
  velocity_only_streaming_ = false;
  external_trajectory_time_ = 0.0;

  RCLCPP_INFO(get_node()->get_logger(), "SpringController activated.");
  return CallbackReturn::SUCCESS;
}

// ============================================================================
// on_deactivate()
// ============================================================================

CallbackReturn SpringController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/)
{
  franka_cartesian_pose_->release_interfaces();
  franka_robot_model_->release_interfaces();
  RCLCPP_INFO(get_node()->get_logger(), "SpringController deactivated.");
  return CallbackReturn::SUCCESS;
}

// ============================================================================
// updateJointStates()
// ============================================================================

void SpringController::updateJointStates()
{
  // Fixed offsets matching state_interface_configuration() order:
  //   [0..15]  FrankaCartesianPoseInterface (16 values)
  //   [16..22] joint positions
  //   [23..29] joint velocities
  constexpr int kPoseOffset     = 16;
  constexpr int kVelocityOffset = 23;

  for (int i = 0; i < num_joints; ++i) {
    q_(i)  = state_interfaces_.at(kPoseOffset     + i).get_value();
    dq_(i) = state_interfaces_.at(kVelocityOffset + i).get_value();
  }
}

// ============================================================================
// calculateDesiredCartesianTrajectory()
// Mirrors ImpedanceController::calculateDesiredTrajectory() in Cartesian space.
// ============================================================================

void SpringController::calculateDesiredCartesianTrajectory()
{
  if (new_command_received_) {
    processExternalCommand();
    new_command_received_ = false;
  }

  // ---- External command active --------------------------------------------
  if (external_command_active_) {

    // ------------------------------------------------------------------
    // VELOCITY STREAMING: Python scripts publish joint velocities.
    // Map dq_cmd through Jacobian → Cartesian velocity → integrate pose.
    // ------------------------------------------------------------------
    if (velocity_only_streaming_) {
      std::array<double, 42> jacobian_array =
          franka_robot_model_->getZeroJacobian(franka::Frame::kEndEffector);
      Eigen::Map<Eigen::Matrix<double, 6, 7>> J(jacobian_array.data());

      Vector6d cart_vel;
      {
        std::lock_guard<std::mutex> lock(command_mutex_);
        cart_vel = J * dq_cmd_;
      }

      // Integrate position
      position_d_target_ += cart_vel.head(3) * elapsed_time_step_;

      // Integrate orientation via angular velocity
      Eigen::Vector3d omega = cart_vel.tail(3);
      const double angle = omega.norm() * elapsed_time_step_;
      if (angle > 1e-10) {
        Eigen::AngleAxisd delta_rot(angle, omega.normalized());
        orientation_d_target_ = Eigen::Quaterniond(delta_rot) * orientation_d_target_;
        orientation_d_target_.normalize();
      }
      return;
    }

    // ------------------------------------------------------------------
    // SMOOTH TRAJECTORY: min-jerk interpolation to external pose target.
    // ------------------------------------------------------------------
    const double T = std::max(trajectory_duration_, 1e-3);
    const double t = std::min(external_trajectory_time_ / T, 1.0);
    const double s = 3.0 * t * t - 2.0 * t * t * t;

    position_d_target_ =
        trajectory_start_position_ +
        s * (external_position_target_ - trajectory_start_position_);

    orientation_d_target_ =
        trajectory_start_orientation_.slerp(s, external_orientation_target_);

    external_trajectory_time_ += elapsed_time_step_;

    const double pos_error = (external_position_target_ - position_d_).norm();
    if (t >= 1.0 && pos_error < 0.005) {
      external_command_active_  = false;
      external_trajectory_time_ = 0.0;
      RCLCPP_INFO(get_node()->get_logger(),
                  "Cartesian target reached (pos_error = %.4f m)", pos_error);
    }
    return;
  }

  // ---- Internal mode behaviour -------------------------------------------
  switch (impedance_mode_) {

    case POSITION_IMPEDANCE:
      position_d_target_    = initial_position_;
      orientation_d_target_ = initial_orientation_;
      break;

    case TRAJECTORY_IMPEDANCE: {
      const double T = std::max(trajectory_duration_, 1e-3);
      const double t = std::min(elapsed_time_ / T, 1.0);
      const double s = 3.0 * t * t - 2.0 * t * t * t;

      position_d_target_ =
          initial_position_ +
          s * (external_position_target_ - initial_position_);
      orientation_d_target_ =
          initial_orientation_.slerp(s, external_orientation_target_);
      break;
    }

    case COMPLIANT_MOTION:
      // Hold current filtered pose — stiffness scaled down in torque calc.
      position_d_target_    = position_d_;
      orientation_d_target_ = orientation_d_;
      break;
  }
}

// ============================================================================
// calculateCartesianImpedanceTorques()
// F = K*Δx - D*ẋ,  τ = Jᵀ*F + τ_coriolis + τ_nullspace
// ============================================================================

SpringController::Vector7d
SpringController::calculateCartesianImpedanceTorques()
{
  // ---- Current EE pose -----------------------------------------------------
  auto [current_orientation, current_position] =
      franka_cartesian_pose_->getCurrentOrientationAndTranslation();

  // ---- 6-DOF Cartesian pose error ------------------------------------------
  Eigen::Vector3d position_error = position_d_ - current_position;

  Eigen::Quaterniond q_d = orientation_d_;
  Eigen::Quaterniond q_c = current_orientation;
  if (q_c.coeffs().dot(q_d.coeffs()) < 0.0) {
    q_d.coeffs() = -q_d.coeffs();
  }
  Eigen::Quaterniond q_err      = q_d * q_c.inverse();
  Eigen::Vector3d    orient_err = q_err.vec();

  Vector6d cartesian_error;
  cartesian_error.head(3) = position_error;
  cartesian_error.tail(3) = orient_err;

  // ---- Robot model ---------------------------------------------------------
  std::array<double, 7> coriolis_array = franka_robot_model_->getCoriolisForceVector();
  Eigen::Map<Vector7d>  coriolis(coriolis_array.data());

  std::array<double, 42> jacobian_array =
      franka_robot_model_->getZeroJacobian(franka::Frame::kEndEffector);
  Eigen::Map<Eigen::Matrix<double, 6, 7>> J(jacobian_array.data());

  // ---- Actual Cartesian velocity -------------------------------------------
  Vector6d cartesian_velocity = J * dq_filtered_;

  // ---- Impedance wrench (scale stiffness in compliant mode) ----------------
  // In compliant mode: scale stiffness by c, damping by sqrt(c) to preserve damping ratio.
  // Critical damping requires D = 2*sqrt(K). If K -> c*K then D -> sqrt(c)*D.
  const double k_scale = (impedance_mode_ == COMPLIANT_MOTION) ? compliance_factor_ : 1.0;
  const double d_scale = (impedance_mode_ == COMPLIANT_MOTION) ? std::sqrt(compliance_factor_) : 1.0;

  Vector6d F_impedance =
      (k_scale * cartesian_stiffness_) * cartesian_error -
      (d_scale * cartesian_damping_) * cartesian_velocity;

  Vector7d tau_task = J.transpose() * F_impedance;

  // ---- Nullspace torques ---------------------------------------------------
  Eigen::MatrixXd JJt   = J * J.transpose();
  Eigen::MatrixXd J_inv = J.transpose() * JJt.inverse();
  Vector7d tau_nullspace =
      (Eigen::MatrixXd::Identity(7, 7) - J.transpose() * J_inv.transpose()) *
      (nullspace_stiffness_ * (q_d_nullspace_ - q_) -
       (2.0 * std::sqrt(nullspace_stiffness_)) * dq_filtered_);

  return tau_task + coriolis + tau_nullspace;
}

// ============================================================================
// processExternalCommand()
// ============================================================================

void SpringController::processExternalCommand()
{
  if (!external_command_active_) { return; }
  trajectory_start_position_    = position_d_;
  trajectory_start_orientation_ = orientation_d_;
  external_trajectory_time_     = 0.0;
}

// ============================================================================
// commandCallback() — geometry_msgs/PoseStamped
// ============================================================================

void SpringController::commandCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!msg) { return; }

  Eigen::Vector3d new_pos(msg->pose.position.x,
                          msg->pose.position.y,
                          msg->pose.position.z);
  Eigen::Quaterniond new_ori(msg->pose.orientation.w,
                             msg->pose.orientation.x,
                             msg->pose.orientation.y,
                             msg->pose.orientation.z);
  new_ori.normalize();

  if (!validateCartesianLimits(new_pos)) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Pose command rejected: [%.3f, %.3f, %.3f] exceeds workspace limit (%.3f m).",
                new_pos.x(), new_pos.y(), new_pos.z(), k_workspace_limit_);
    return;
  }

  std::lock_guard<std::mutex> lock(command_mutex_);
  external_position_target_    = new_pos;
  external_orientation_target_ = new_ori;
  external_command_active_     = true;
  velocity_only_streaming_     = false;
  new_command_received_        = true;

  RCLCPP_INFO(get_node()->get_logger(),
              "Cartesian pose command: [%.3f, %.3f, %.3f]",
              new_pos.x(), new_pos.y(), new_pos.z());
}

// ============================================================================
// jointCommandCallback() — sensor_msgs/JointState
// ============================================================================

void SpringController::jointCommandCallback(
    const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg) { return; }

  const bool has_vel = (msg->velocity.size() == static_cast<size_t>(num_joints));
  if (!has_vel) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                         "Joint command: velocity field must have %d elements. Ignoring.",
                         num_joints);
    return;
  }

  std::lock_guard<std::mutex> lock(command_mutex_);
  for (int i = 0; i < num_joints; ++i) {
    dq_cmd_(i) = msg->velocity[i];
  }
  external_command_active_ = true;
  velocity_only_streaming_ = true;
  new_command_received_    = true;
}

// ============================================================================
// cartesianVelCmdCallback() — std_msgs/Float64MultiArray
// Primary interface for Python pick-and-place scripts.
// Same topic / message type as joint_velocity_controller / impedance_controller.
// ============================================================================

void SpringController::cartesianVelCmdCallback(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
  if (!msg || msg->data.size() != static_cast<size_t>(num_joints)) {
    RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 2000,
        "spring_controller: expected %d velocities on '%s', got %zu — ignoring.",
        num_joints, cmd_topic_.c_str(), msg ? msg->data.size() : 0UL);
    return;
  }

  std::lock_guard<std::mutex> lock(command_mutex_);
  for (int i = 0; i < num_joints; ++i) {
    dq_cmd_(i) = msg->data[i];
  }
  external_command_active_ = true;
  velocity_only_streaming_ = true;
  new_command_received_    = true;
}

// ============================================================================
// impedanceConfigCallback() — std_msgs/String
// Mirrors ImpedanceController::impedanceConfigCallback() exactly.
// Commands: stop | home | mode:<n> | compliance:<val> | trajectory_duration:<val>
// ============================================================================

void SpringController::impedanceConfigCallback(
    const std_msgs::msg::String::SharedPtr msg)
{
  if (!msg) { return; }
  const std::string command = msg->data;

  if (command == "stop") {
    std::lock_guard<std::mutex> lock(command_mutex_);
    external_command_active_ = false;
    velocity_only_streaming_ = false;
    dq_cmd_.setZero();
    position_d_target_    = position_d_;
    orientation_d_target_ = orientation_d_;
    RCLCPP_INFO(get_node()->get_logger(), "spring_controller: stop.");
    return;
  }

  if (command == "home") {
    std::lock_guard<std::mutex> lock(command_mutex_);
    external_position_target_    = initial_position_;
    external_orientation_target_ = initial_orientation_;
    external_command_active_     = true;
    velocity_only_streaming_     = false;
    new_command_received_        = true;
    RCLCPP_INFO(get_node()->get_logger(), "spring_controller: homing.");
    return;
  }

  if (command.rfind("mode:", 0) == 0) {
    const std::string mode_str = command.substr(5);
    if (mode_str == "position_impedance")   { impedance_mode_ = POSITION_IMPEDANCE; }
    else if (mode_str == "trajectory_impedance") { impedance_mode_ = TRAJECTORY_IMPEDANCE; }
    else if (mode_str == "compliant_motion") { impedance_mode_ = COMPLIANT_MOTION; }
    else {
      RCLCPP_WARN(get_node()->get_logger(),
                  "spring_controller: unknown mode '%s'", mode_str.c_str());
      return;
    }
    RCLCPP_INFO(get_node()->get_logger(),
                "spring_controller: mode → '%s'", mode_str.c_str());
    return;
  }

  if (command.rfind("compliance:", 0) == 0) {
    try {
      compliance_factor_ = std::clamp(
          std::stod(command.substr(std::string("compliance:").size())), 0.0, 2.0);
      RCLCPP_INFO(get_node()->get_logger(),
                  "spring_controller: compliance_factor → %.2f", compliance_factor_);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_node()->get_logger(),
                  "spring_controller: bad compliance value — %s", e.what());
    }
    return;
  }

  if (command.rfind("trajectory_duration:", 0) == 0) {
    try {
      trajectory_duration_ = std::max(
          0.1, std::stod(command.substr(std::string("trajectory_duration:").size())));
      RCLCPP_INFO(get_node()->get_logger(),
                  "spring_controller: trajectory_duration → %.2f s", trajectory_duration_);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_node()->get_logger(),
                  "spring_controller: bad trajectory_duration — %s", e.what());
    }
    return;
  }

  RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                       "spring_controller: unknown config command '%s'", command.c_str());
}

// ============================================================================
// applyVelocityFilter()
// ============================================================================

void SpringController::applyVelocityFilter(double alpha)
{
  alpha        = std::clamp(alpha, 0.0, 1.0);
  dq_filtered_ = (1.0 - alpha) * dq_filtered_ + alpha * dq_;
}

// ============================================================================
// validateCartesianLimits()
// ============================================================================

bool SpringController::validateCartesianLimits(
    const Eigen::Vector3d& position) const
{
  return position.norm() <= k_workspace_limit_;
}

// ============================================================================
// saturateTorqueRate()
// ============================================================================

SpringController::Vector7d
SpringController::saturateTorqueRate(const Vector7d& tau_d_calculated,
                                                  const Vector7d& tau_J_d)
{
  Vector7d tau_saturated;
  for (int i = 0; i < num_joints; ++i) {
    const double diff = tau_d_calculated(i) - tau_J_d(i);
    tau_saturated(i) =
        tau_J_d(i) + std::max(std::min(diff, k_delta_tau_max_), -k_delta_tau_max_);
  }
  return tau_saturated;
}

}  // namespace iitgn_controllers

PLUGINLIB_EXPORT_CLASS(iitgn_controllers::SpringController,
                       controller_interface::ControllerInterface)