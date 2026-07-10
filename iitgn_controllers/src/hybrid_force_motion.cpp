/*
 * FILE ORGANIZATION
 * -----------------
 * 1. Interface configuration
 * 2. Lifecycle
 * 3. Main update loop
 * 4. State update
 * 5. Contact state machine
 * 6. Motion control
 * 7. Force control
 * 8. Torque computation
 * 9. Safety utilities
 * 10. ROS callbacks
 * 11. Runtime parameter updates
 */

// ============================================================================
// 1. Includes
// Purpose: Include necessary ROS2, pluginlib, and standard library headers.
// ============================================================================
#include <iitgn_controllers/hybrid_force_motion_controller_v3.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

// ============================================================================
// 2. Namespace
// Purpose: Encapsulate controller classes and methods within the package namespace.
// ============================================================================
namespace iitgn_controllers {

// ============================================================================
// 3. Local helper functions (anonymous namespace)
// Purpose: Provide translation-unit-local mathematical and initialization helpers.
// ============================================================================
namespace {

/*
 * Populates a 6x6 diagonal matrix from a vector of 6 elements.
 * Inputs: v (vector of size 6), M (target 6x6 matrix), name (parameter name), logger (ROS logger)
 * Outputs: bool (true on success, false if size mismatch)
 * Side effects: Modifies the matrix M in place; logs fatal error if sizes mismatch.
 */
bool fillDiag6(const std::vector<double>& v, Eigen::Matrix<double,6,6>& M, const char* name, rclcpp::Logger logger) 
{
  if (v.size() != 6) {
    RCLCPP_FATAL(logger, "%s needs exactly 6 elements, got %zu", name, v.size());
    return false;
  }
  
  M.setZero();
  for (int i = 0; i < 6; ++i) {
    M(i,i) = v[i];
  }
  
  return true;
}

/*
 * Checks if a 6x6 matrix has strictly non-negative diagonal elements.
 * Inputs: M (6x6 matrix to check)
 * Outputs: bool (true if all diagonals are >= 0, false otherwise)
 * Side effects: None.
 * Note: Critical Issue #6 - rejects invalid gains to maintain Lyapunov stability.
 */
bool diagNonNegative(const Eigen::Matrix<double,6,6>& M) 
{
  for (int i = 0; i < 6; ++i) {
    if (M(i,i) < 0.0) {
      return false;
    }
  }
  return true;
}

}  // namespace


// ============================================================================
// 4. Interface configuration functions
// Purpose: Define required and provided hardware interfaces for ROS2 control.
// ============================================================================

/*
 * Specifies the joint effort command interfaces required by this controller.
 * Inputs: None.
 * Outputs: InterfaceConfiguration (List of interface names).
 * Side effects: None.
 */
controller_interface::InterfaceConfiguration
HybridForceMotionController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  
  return config;
}

/*
 * Specifies the state interfaces required (pose, joint pos/vel, robot model).
 * Inputs: None.
 * Outputs: InterfaceConfiguration (List of interface names).
 * Side effects: None.
 */
controller_interface::InterfaceConfiguration
HybridForceMotionController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  for (const auto& n : franka_cartesian_pose_->get_state_interface_names()) {
    config.names.push_back(n);
  }
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
  }
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  }
  for (const auto& n : franka_robot_model_->get_state_interface_names()) {
    config.names.push_back(n);
  }
  
  return config;
}


// ============================================================================
// 5. Lifecycle functions
// Purpose: Handle controller transitions: initialization, configuration, activation, deactivation.
// ============================================================================

/*
 * Initializes the controller and declares all ROS parameters.
 * Inputs: None.
 * Outputs: CallbackReturn (SUCCESS or ERROR).
 * Side effects: Declares ROS parameters internally.
 */
CallbackReturn HybridForceMotionController::on_init()
{
  try {
    auto_declare<std::string>("arm_id", "fr3");
    auto_declare<std::string>("wrench_topic", "/ft_sensor/wrench");
    auto_declare<std::string>("command_topic", "/hybrid_command");
    auto_declare<std::string>("config_topic", "/hybrid_command_config");
    auto_declare<std::vector<double>>("k_p_motion", {});
    auto_declare<std::vector<double>>("k_v_motion", {});
    auto_declare<std::vector<double>>("k_v_force", {});
    auto_declare<std::vector<double>>("k_fp", {});
    auto_declare<std::vector<double>>("k_fi", {});
    auto_declare<double>("lambda_damping_min", 5.0);
    auto_declare<double>("lambda_damping_max", 80.0);
    auto_declare<double>("sigma_min_warn", 0.02);
    auto_declare<double>("sigma_min_critical", 0.003);
    auto_declare<double>("contact_threshold", 0.5);
    auto_declare<double>("contact_release_ratio", 0.3);
    auto_declare<double>("delta_tau_max", 1.0);
    auto_declare<double>("velocity_filter_alpha", 0.3);
    auto_declare<double>("k_vq", 0.2);
    auto_declare<double>("contact_debounce_time", 0.03);
    auto_declare<double>("release_debounce_time", 0.03);
    auto_declare<double>("impact_blend_duration", 0.03);
    auto_declare<double>("approach_timeout", 5.0);
    auto_declare<double>("wrench_filter_alpha", 0.2);
    auto_declare<double>("wrench_timeout", 0.1);
    auto_declare<double>("max_force_error", 50.0);
    auto_declare<std::vector<double>>("surface_normal", {0.0, 0.0, 1.0});
    auto_declare<std::vector<double>>("workspace_min", {-0.75, -0.75, 0.02});
    auto_declare<std::vector<double>>("workspace_max", {0.75, 0.75, 1.20});
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init exception: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

/*
 * Configures the controller, reading parameters and setting up ROS pub/sub/services.
 * Inputs: rclcpp_lifecycle::State (current lifecycle state).
 * Outputs: CallbackReturn (SUCCESS, FAILURE, or ERROR).
 * Side effects: Initializes semantic components, subscribers, bounds, and matrices.
 */
CallbackReturn HybridForceMotionController::on_configure(const rclcpp_lifecycle::State&)
{
  try {
    auto node = get_node();
    auto logger = node->get_logger();
    
    // --- [ String Parameter Initialization ] ---
    arm_id_        = node->get_parameter("arm_id").as_string();
    wrench_topic_  = node->get_parameter("wrench_topic").as_string();
    command_topic_ = node->get_parameter("command_topic").as_string();
    config_topic_  = node->get_parameter("config_topic").as_string();

    // --- [ Matrix and Gain Configuration ] ---
    {
      std::lock_guard<std::mutex> lock(params_mutex_);
      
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

      if (!diagNonNegative(k_p_motion_) || !diagNonNegative(k_v_motion_) ||
          !diagNonNegative(k_v_force_)  || !diagNonNegative(k_fp_) || !diagNonNegative(k_fi_)) {
        RCLCPP_FATAL(logger, "Negative gain detected in k_p_motion/k_v_motion/k_v_force/k_fp/k_fi — refusing to configure.");
        return CallbackReturn::FAILURE;
      }

      // --- [ Scalar Parameter Initialization ] ---
      lambda_damping_min_    = node->get_parameter("lambda_damping_min").as_double();
      lambda_damping_max_    = node->get_parameter("lambda_damping_max").as_double();
      sigma_min_warn_        = node->get_parameter("sigma_min_warn").as_double();
      sigma_min_critical_    = node->get_parameter("sigma_min_critical").as_double();
      contact_threshold_     = node->get_parameter("contact_threshold").as_double();
      contact_release_ratio_ = node->get_parameter("contact_release_ratio").as_double();
      k_delta_tau_max_       = node->get_parameter("delta_tau_max").as_double();
      velocity_filter_alpha_ = std::clamp(node->get_parameter("velocity_filter_alpha").as_double(), 0.0, 1.0);
      k_vq_                  = node->get_parameter("k_vq").as_double();
      contact_debounce_time_ = node->get_parameter("contact_debounce_time").as_double();
      release_debounce_time_ = node->get_parameter("release_debounce_time").as_double();
      impact_blend_duration_ = node->get_parameter("impact_blend_duration").as_double();
      approach_timeout_      = node->get_parameter("approach_timeout").as_double();
      wrench_filter_alpha_   = std::clamp(node->get_parameter("wrench_filter_alpha").as_double(), 0.0, 1.0);
      wrench_timeout_        = node->get_parameter("wrench_timeout").as_double();
      max_force_error_       = node->get_parameter("max_force_error").as_double();

      if (lambda_damping_min_ < 0.0 || lambda_damping_max_ < lambda_damping_min_ ||
          contact_threshold_ < 0.0 || k_delta_tau_max_ <= 0.0 || k_vq_ < 0.0) {
        RCLCPP_FATAL(logger, "Invalid scalar parameter (negative damping/threshold, or non-positive delta_tau_max) — refusing to configure.");
        return CallbackReturn::FAILURE;
      }

      // --- [ Vectors and Bounds ] ---
      auto n_vec = node->get_parameter("surface_normal").as_double_array();
      if (n_vec.size() == 3) {
        Eigen::Vector3d n(n_vec[0], n_vec[1], n_vec[2]);
        if (n.norm() > 1e-6) surface_normal_ = n.normalized();
      }
      
      auto wmin = node->get_parameter("workspace_min").as_double_array();
      auto wmax = node->get_parameter("workspace_max").as_double_array();
      if (wmin.size() == 3) workspace_min_ = Eigen::Vector3d(wmin[0], wmin[1], wmin[2]);
      if (wmax.size() == 3) workspace_max_ = Eigen::Vector3d(wmax[0], wmax[1], wmax[2]);
    }

    // --- [ Semantic Components ] ---
    franka_cartesian_pose_ = std::make_unique<franka_semantic_components::FrankaCartesianPoseInterface>(
        franka_semantic_components::FrankaCartesianPoseInterface("", false));
    franka_robot_model_ = std::make_unique<franka_semantic_components::FrankaRobotModel>(
        franka_semantic_components::FrankaRobotModel(
            arm_id_ + "/" + k_robot_model_interface_name,
            arm_id_ + "/" + k_robot_state_interface_name));

    // --- [ ROS Subscribers and Handlers ] ---
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    
    wrench_subscriber_ = node->create_subscription<geometry_msgs::msg::WrenchStamped>(
        wrench_topic_, qos, std::bind(&HybridForceMotionController::wrenchCallback, this, std::placeholders::_1));
        
    command_subscriber_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        command_topic_, qos, std::bind(&HybridForceMotionController::commandCallback, this, std::placeholders::_1));
        
    config_subscriber_ = node->create_subscription<std_msgs::msg::String>(
        config_topic_, rclcpp::QoS(10), std::bind(&HybridForceMotionController::configCallback, this, std::placeholders::_1));

    parameter_callback_handle_ = node->add_on_set_parameters_callback(
        std::bind(&HybridForceMotionController::parametersCallback, this, std::placeholders::_1));

    RCLCPP_INFO(node->get_logger(), "HybridForceMotionController (v3) configured. wrench_topic=%s",
                wrench_topic_.c_str());
                
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_configure exception: %s", e.what());
    return CallbackReturn::ERROR;
  }
  
  return CallbackReturn::SUCCESS;
}

/*
 * Activates the controller, assigning interfaces and resetting state variables.
 * Inputs: rclcpp_lifecycle::State (current lifecycle state).
 * Outputs: CallbackReturn (SUCCESS).
 * Side effects: Resets errors, torques, timers, and flags. Claims semantic interfaces.
 */
CallbackReturn HybridForceMotionController::on_activate(const rclcpp_lifecycle::State&)
{
  franka_cartesian_pose_->assign_loaned_state_interfaces(state_interfaces_);
  franka_robot_model_->assign_loaned_state_interfaces(state_interfaces_);
  
  initialization_flag_ = true;
  tau_J_d_.setZero();
  tau_last_safe_.setZero();
  dq_filtered_.setZero();
  force_error_integral_.setZero();
  
  phase_ = FREE_MOTION;
  contact_debounce_elapsed_ = 0.0;
  release_debounce_elapsed_ = 0.0;
  blend_elapsed_ = 0.0;
  approach_elapsed_ = 0.0;
  singularity_flag_ = false;
  
  f_d_.setZero();
  wrench_meas_.setZero();
  wrench_filtered_.setZero();
  wrench_received_once_ = false;
  wrench_stale_ = true;
  
  return CallbackReturn::SUCCESS;
}

/*
 * Deactivates the controller and releases claimed semantic interfaces.
 * Inputs: rclcpp_lifecycle::State (current lifecycle state).
 * Outputs: CallbackReturn (SUCCESS).
 * Side effects: Releases hardware interface claims.
 */
CallbackReturn HybridForceMotionController::on_deactivate(const rclcpp_lifecycle::State&)
{
  franka_cartesian_pose_->release_interfaces();
  franka_robot_model_->release_interfaces();
  return CallbackReturn::SUCCESS;
}


// ============================================================================
// 6. Main control loop
// Purpose: Periodically computes and sends effort commands to the hardware.
// ============================================================================

/*
 * Main runtime loop executing control logic every cycle.
 * Inputs: time (current time), period (duration of control cycle).
 * Outputs: controller_interface::return_type (OK).
 * Side effects: Reads states, updates models, computes torques, sets joint commands.
 *
 * v3 ordering change vs v2: kinematics (J0_) are now computed ONCE per cycle
 * in updateKinematicsCache() and cached.
 * Finite-value gate (Critical Issue #18): prevents bad outputs from faulting joints.
 */
controller_interface::return_type
HybridForceMotionController::update(const rclcpp::Time& /*time*/, const rclcpp::Duration& period)
{
  // ---------------------------------------------------------
  // Block 1: Time, State, and Kinematic Updates
  // ---------------------------------------------------------
  const double dt = std::max(period.seconds(), 1e-6);
  double alpha;

  updateJointStates();

  {
    std::lock_guard<std::mutex> lock(params_mutex_); 
    alpha = velocity_filter_alpha_; 
  }
  
  applyVelocityFilter(alpha);
  updateKinematicsCache();   // NEW: caches J0_

  if (initialization_flag_) {
    auto [ori, pos] = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
    p_d_ = pos; 
    R_d_ = ori; 
    dp_d_.setZero(); 
    ddp_d_.setZero();
    initialization_flag_ = false;
  }

  // ---------------------------------------------------------
  // Block 2: Wrench Staleness Check
  // ---------------------------------------------------------
  // Wrench staleness check (Critical Issue #2 partial: timeout detection).
  {
    std::lock_guard<std::mutex> lock(wrench_mutex_);
    double timeout;
    
    { 
      std::lock_guard<std::mutex> lock2(params_mutex_); 
      timeout = wrench_timeout_; 
    }
    
    const double age = wrench_received_once_
        ? std::chrono::duration<double>(std::chrono::steady_clock::now() - last_wrench_time_).count()
        : std::numeric_limits<double>::infinity();
        
    wrench_stale_ = (age > timeout);
    if (wrench_stale_) {
      // Do not command force in a constrained direction off a stale reading —
      // treat as though desired/measured force is zero so Fa* saturates to a
      // small correction rather than integrating on garbage.
      wrench_filtered_.setZero();
    }
  }

  // ---------------------------------------------------------
  // Block 3: Phase Evaluation and Subspace Geometry
  // ---------------------------------------------------------
  updateContactPhase(dt);        // NEW signature: debounce + blend + velocity check + timeout
  Omega_ = computeOmega();
  Omega_bar_ = Matrix6d::Identity() - Omega_;

  // ---------------------------------------------------------
  // Block 4: Torque Computation and Safety Validation
  // ---------------------------------------------------------
  Vector7d tau_d = calculateHybridTorques(dt);

  if (!allFinite(tau_d)) {
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                           "HybridForceMotionController: non-finite torque computed, "
                           "holding last safe command.");
    tau_d = tau_last_safe_;
  }

  tau_d = saturateTorqueRate(tau_d, tau_J_d_, k_delta_tau_max_);
  tau_J_d_ = tau_d;

  // ---------------------------------------------------------
  // Block 5: Command Dispatch
  // ---------------------------------------------------------
  for (int i = 0; i < num_joints; ++i) {
    tau_d(i) = std::clamp(tau_d(i), -max_torques[i], max_torques[i]);
    command_interfaces_[i].set_value(tau_d(i));
  }
  
  tau_last_safe_ = tau_d;
  
  return controller_interface::return_type::OK;
}


// ============================================================================
// 7. State update / sensor update functions
// Purpose: Pull raw data from hardware interfaces and filter standard signals.
// ============================================================================

/*
 * Reads current joint positions and velocities from the hardware interface.
 * Inputs: None.
 * Outputs: None.
 * Side effects: Updates q_ and dq_ member variables.
 */
void HybridForceMotionController::updateJointStates()
{
  constexpr int kPoseOffset = 16, kVelOffset = 23;
  for (int i = 0; i < num_joints; ++i) {
    q_(i)  = state_interfaces_.at(kPoseOffset + i).get_value();
    dq_(i) = state_interfaces_.at(kVelOffset + i).get_value();
  }
}

/*
 * Applies an exponentially weighted moving average filter to joint velocities.
 * Inputs: alpha (filter coefficient, 0.0 to 1.0).
 * Outputs: None.
 * Side effects: Updates dq_filtered_.
 */
void HybridForceMotionController::applyVelocityFilter(double alpha)
{
  alpha = std::clamp(alpha, 0.0, 1.0);
  dq_filtered_ = (1.0 - alpha) * dq_filtered_ + alpha * dq_;
}

/*
 * Fetches and caches the base Jacobian (J0) for the current cycle.
 * Inputs: None.
 * Outputs: None.
 * Side effects: Updates J0_ member variable via robot model.
 */
void HybridForceMotionController::updateKinematicsCache()
{
  std::array<double, 42> J0_arr = franka_robot_model_->getZeroJacobian(franka::Frame::kEndEffector);
  J0_ = Eigen::Map<Jacobian6x7>(J0_arr.data());
}

/*
 * Computes the projection of the filtered wrench along the expected surface normal.
 * Inputs: None.
 * Outputs: double (normal force).
 * Side effects: Locks wrench_mutex_.
 */
double HybridForceMotionController::computeNormalForce() const
{
  Eigen::Vector3d f;
  { 
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(wrench_mutex_)); 
    f = wrench_filtered_.head<3>(); 
  }
  return surface_normal_.dot(f);
}

/*
 * Computes normal-direction Cartesian velocity to check approach movement.
 * Inputs: None.
 * Outputs: double (velocity scalar).
 * Side effects: None.
 */
double HybridForceMotionController::computeNormalVelocity() const
{
  Vector6d cart_vel = J0_ * dq_filtered_;
  return surface_normal_.dot(cart_vel.head<3>());
}


// ============================================================================
// 8. Contact phase state machine
// Purpose: Progressively track whether the robot is free, approaching, blending, or in contact.
// ============================================================================

/*
 * Evaluates conditions and transitions the contact state machine based on force/velocity.
 * Inputs: dt (time step duration).
 * Outputs: None.
 * Side effects: Transitions phase_ and updates elapsed timers.
 * * Additions vs v2:
 * - Debounce timers (Critical Issue #4)
 * - Velocity checks (Strong Rec: Velocity Check Before Contact)
 * - IMPACT_BLEND transition (Critical Issue #3)
 * - Approach timeout (Strong Rec)
 */
void HybridForceMotionController::updateContactPhase(double dt)
{
  // ---------------------------------------------------------
  // Block 1: Parameter Fetch
  // ---------------------------------------------------------
  double threshold, release_ratio, debounce_t, release_t, blend_t, timeout_t;
  {
    std::lock_guard<std::mutex> lock(params_mutex_);
    threshold = contact_threshold_;
    release_ratio = contact_release_ratio_;
    debounce_t = contact_debounce_time_;
    release_t = release_debounce_time_;
    blend_t = impact_blend_duration_;
    timeout_t = approach_timeout_;
  }

  // ---------------------------------------------------------
  // Block 2: Condition Evaluation
  // ---------------------------------------------------------
  const double f_n = computeNormalForce();
  const double v_n = computeNormalVelocity();
  
  const bool force_says_contact = std::abs(f_n) > threshold && v_n < 0.0;
  const bool force_says_release = std::abs(f_n) < release_ratio * threshold;

  // ---------------------------------------------------------
  // Block 3: State Transitions
  // ---------------------------------------------------------
  switch (phase_) {
    case FREE_MOTION:
      approach_elapsed_ = 0.0;
      contact_debounce_elapsed_ = 0.0;
      // Transition to APPROACHING_SURFACE driven externally (configCallback "approach")
      break;

    case APPROACHING_SURFACE:
      f_d_.setZero();   // no force setpoint pre-contact
      approach_elapsed_ += dt;
      
      if (force_says_contact) {
        contact_debounce_elapsed_ += dt;
        if (contact_debounce_elapsed_ >= debounce_t) {
          phase_ = IMPACT_BLEND;
          blend_elapsed_ = 0.0;
          force_error_integral_.setZero();
        }
      } else {
        contact_debounce_elapsed_ = 0.0;
      }
      
      if (approach_elapsed_ > timeout_t) {
        RCLCPP_WARN(get_node()->get_logger(),
                    "HybridForceMotionController: approach timed out after %.2f s, aborting to FREE_MOTION.",
                    approach_elapsed_);
        phase_ = FREE_MOTION;
        approach_elapsed_ = 0.0;
      }
      break;

    case IMPACT_BLEND:
      blend_elapsed_ += dt;
      if (blend_elapsed_ >= blend_t) {
        phase_ = IN_CONTACT;
      }
      // If force disappears again mid-blend (bounced off), fall back to approaching
      if (force_says_release) {
        phase_ = APPROACHING_SURFACE;
        contact_debounce_elapsed_ = 0.0;
      }
      break;

    case IN_CONTACT:
      if (force_says_release) {
        release_debounce_elapsed_ += dt;
        if (release_debounce_elapsed_ >= release_t) {
          phase_ = APPROACHING_SURFACE;
          release_debounce_elapsed_ = 0.0;
        }
      } else {
        release_debounce_elapsed_ = 0.0;
      }
      break;
  }
}


// ============================================================================
// 9. Core control computations
// Purpose: Implement individual algorithmic components of the hybrid control law.
// ============================================================================

/*
 * Generates the motion selection matrix (Omega) based on current phase and constraints.
 * Inputs: None.
 * Outputs: Matrix6d (Diagonal selection matrix).
 * Side effects: None.
 */
Matrix6d HybridForceMotionController::computeOmega() const
{
  Matrix6d Omega = Matrix6d::Identity();
  if (phase_ == APPROACHING_SURFACE || phase_ == IMPACT_BLEND || phase_ == IN_CONTACT) {
    for (int i = 0; i < 6; ++i) {
      if (constrained_axes_[i]) Omega(i,i) = 0.0;
    }
  }
  return Omega;
}

/*
 * Computes angular position error using Rodrigues cross-product formulation.
 * Inputs: None.
 * Outputs: Vector6d (Rotational error mapped into 6D format with zeroed translation).
 * Side effects: None.
 */
Vector6d HybridForceMotionController::computeOrientationError() const
{
  auto [ori, pos] = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
  Eigen::Quaterniond q_d = R_d_;
  
  if (ori.coeffs().dot(q_d.coeffs()) < 0.0) {
    q_d.coeffs() = -q_d.coeffs();
  }
  
  Eigen::Matrix3d R = ori.toRotationMatrix();
  Eigen::Matrix3d Rd = q_d.toRotationMatrix();
  
  Vector6d err = Vector6d::Zero();
  err.tail<3>() = 0.5 * (R.col(0).cross(Rd.col(0)) + R.col(1).cross(Rd.col(1)) + R.col(2).cross(Rd.col(2)));
  return err;
}

/*
 * Calculates the operational space motion force (Fm*) for unconstrained axes.
 * Inputs: J0 (Cached base Jacobian).
 * Outputs: Vector6d (Motion task spatial force).
 * Side effects: Locks params_mutex_.
 */
Vector6d HybridForceMotionController::computeFmStar(const Jacobian6x7& J0) const
{
  auto [ori, pos] = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
  Vector6d cart_vel = J0 * dq_filtered_;
  
  Eigen::Vector3d dp = cart_vel.head<3>();
  Eigen::Vector3d omega_meas = cart_vel.tail<3>();

  Matrix6d kp, kv;
  { 
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); 
    kp = k_p_motion_; 
    kv = k_v_motion_; 
  }

  Vector6d Fm = Vector6d::Zero();
  Fm.head<3>() = -kv.block<3,3>(0,0) * (dp - dp_d_) - kp.block<3,3>(0,0) * (pos - p_d_) + ddp_d_;

  Vector6d err = computeOrientationError();
  Fm.tail<3>() = -kv.block<3,3>(3,3) * (omega_meas - omega_d_) - kp.block<3,3>(3,3) * err.tail<3>() + domega_d_;
  
  return Fm;
}

/*
 * Calculates pre-contact damping force (Fs*) to stabilize approach.
 * Inputs: J0 (Cached base Jacobian).
 * Outputs: Vector6d (Damping force command).
 * Side effects: Locks params_mutex_.
 */
Vector6d HybridForceMotionController::computeFsStar(const Jacobian6x7& J0) const
{
  Vector6d cart_vel = J0 * dq_filtered_;
  Matrix6d kvf;
  { 
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); 
    kvf = k_v_force_; 
  }
  return -kvf * cart_vel;
}

/*
 * Calculates active PI force tracking command (Fa*) for constrained axes.
 * Inputs: dt (Time step for integration).
 * Outputs: Vector6d (Force tracking command).
 * Side effects: Updates force_error_integral_. Locks mutexes.
 */
Vector6d HybridForceMotionController::computeFaStar(double dt)
{
  Vector6d wrench;
  { 
    std::lock_guard<std::mutex> lock(wrench_mutex_); 
    wrench = wrench_filtered_; 
  }
  
  Vector6d f_d = f_d_;
  Vector6d error = f_d - wrench;
  
  double max_err;
  Matrix6d kfp, kfi;
  { 
    std::lock_guard<std::mutex> lock(params_mutex_); 
    max_err = max_force_error_; 
    kfp = k_fp_; 
    kfi = k_fi_; 
  }
  
  error = error.cwiseMax(-max_err).cwiseMin(max_err);

  // Conditional integration to avoid windup
  const Vector6d trial_output = kfp * error + kfi * force_error_integral_;
  const bool likely_saturated = trial_output.cwiseAbs().maxCoeff() > max_torques[num_joints - 1] * 2.0;
  
  if (!likely_saturated) {
    force_error_integral_ += error * dt;
    force_error_integral_ = force_error_integral_.cwiseMax(-10.0).cwiseMin(10.0);
  }

  return kfp * error + kfi * force_error_integral_;
}

/*
 * Computes null-space damping task (Frs*).
 * Inputs: J0 (Cached base Jacobian).
 * Outputs: Vector6d (Joint damping task term).
 * Side effects: Locks params_mutex_.
 */
Vector6d HybridForceMotionController::computeFrsStar(const Jacobian6x7& J0) const
{
  double k_vq;
  { 
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); 
    k_vq = k_vq_; 
  }
  Vector6d x_dot = J0 * dq_filtered_;
  return k_vq * x_dot;
}

/*
 * Computes the joint-space stabilizing damping torque (Gamma_s).
 * Inputs: A (Mass matrix).
 * Outputs: Vector7d (Damping torque).
 * Side effects: Locks params_mutex_.
 */
Vector7d HybridForceMotionController::computeGammaS(const Matrix7d& A) const
{
  double k_vq;
  { 
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); 
    k_vq = k_vq_; 
  }
  return -k_vq * A * dq_filtered_;
}


// ============================================================================
// 10. Kinematics & dynamics utilities
// Purpose: Advanced matrix computations and final hybrid torque assembly.
// ============================================================================

/*
 * Calculates adaptive singularity damping scalar based on minimum singular value.
 * Inputs: JAJt (J0 * A^-1 * J0^T).
 * Outputs: double (lambda scalar for operational space damping).
 * Side effects: Locks params_mutex_, sets singularity_flag_, issues warning if critical.
 */
double HybridForceMotionController::computeAdaptiveLambda(const Matrix6d& JAJt)
{
  double lam_min, lam_max, sig_warn, sig_crit;
  {
    std::lock_guard<std::mutex> lock(params_mutex_);
    lam_min = lambda_damping_min_;
    lam_max = lambda_damping_max_;
    sig_warn = sigma_min_warn_;
    sig_crit = sigma_min_critical_;
  }

  Eigen::SelfAdjointEigenSolver<Matrix6d> es(JAJt, Eigen::EigenvaluesOnly);
  const double sigma_min = es.eigenvalues().minCoeff();

  singularity_flag_ = (sigma_min <= sig_crit);
  if (singularity_flag_) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 500,
                          "HybridForceMotionController: near singular configuration "
                          "(sigma_min=%.5f <= critical=%.5f). Consider Section VIII "
                          "null-space/rate-control handling for the affected axis.",
                          sigma_min, sig_crit);
  }

  if (sigma_min >= sig_warn) return lam_min;
  if (sigma_min <= sig_crit) return lam_max;

  const double t = (sig_warn - sigma_min) / std::max(sig_warn - sig_crit, 1e-9);
  return lam_min + t * (lam_max - lam_min);
}

/*
 * Aggregates all model parameters and control forces to construct the final joint torque array.
 * Inputs: dt (Time step).
 * Outputs: Vector7d (Target joint torques. NaN vector on matrix failure).
 * Side effects: Solves mass matrix via LDLT. Updates parameter lambda diagnostic.
 */
Vector7d HybridForceMotionController::calculateHybridTorques(double dt)
{
  // ---------------------------------------------------------
  // Block 1: Kinematics and Dynamics state retrieval
  // ---------------------------------------------------------
  const Jacobian6x7& J0 = J0_;

  std::array<double, 49> A_arr = franka_robot_model_->getMassMatrix();
  Eigen::Map<Matrix7d> A(A_arr.data());

  Eigen::LDLT<Matrix7d> A_ldlt(A);
  if (A_ldlt.info() != Eigen::Success) {
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                           "HybridForceMotionController: mass matrix A is not PD (LDLT failed).");
    Vector7d nan_out;
    nan_out.setConstant(std::numeric_limits<double>::quiet_NaN());
    return nan_out;
  }

  std::array<double, 7> coriolis_arr = franka_robot_model_->getCoriolisForceVector();
  Eigen::Map<Vector7d> b(coriolis_arr.data());
  std::array<double, 7> gravity_arr = franka_robot_model_->getGravityForceVector();
  Eigen::Map<Vector7d> g(gravity_arr.data());

  // ---------------------------------------------------------
  // Block 2: Operational-Space Damping (Lambda_r0)
  // ---------------------------------------------------------
  // J0*A^{-1}*J0^T without explicitly materializing A^{-1}
  Matrix7d Ainv_J0t = A_ldlt.solve(J0.transpose());
  Matrix6d JAJt = J0 * Ainv_J0t;

  const double lambda = computeAdaptiveLambda(JAJt);
  { 
    std::lock_guard<std::mutex> lock(params_mutex_); 
    lambda_damping_ = lambda; 
  }

  Eigen::LDLT<Matrix6d> Lr0_ldlt(JAJt + lambda * Matrix6d::Identity());
  Matrix6d Lambda_r0;
  if (Lr0_ldlt.info() == Eigen::Success) {
    Lambda_r0 = Lr0_ldlt.solve(Matrix6d::Identity());
  } else {
    Vector7d nan_out;
    nan_out.setConstant(std::numeric_limits<double>::quiet_NaN());
    return nan_out;
  }

  // ---------------------------------------------------------
  // Block 3: Control Law Components
  // ---------------------------------------------------------
  Vector6d Fm_star  = computeFmStar(J0);
  Vector6d Fs_star  = computeFsStar(J0);
  Vector6d Fa_star  = computeFaStar(dt);
  Vector6d Frs_star = computeFrsStar(J0);

  // ---------------------------------------------------------
  // Block 4: Impact Blend Mixing
  // ---------------------------------------------------------
  Vector6d force_branch;
  Vector6d active_branch;

  if (phase_ == IMPACT_BLEND) {
    double blend_t;
    { 
      std::lock_guard<std::mutex> lock(params_mutex_); 
      blend_t = impact_blend_duration_; 
    }
    const double a = std::clamp(blend_elapsed_ / std::max(blend_t, 1e-6), 0.0, 1.0);
    force_branch = (1.0 - a) * (Omega_bar_ * Fs_star);
    active_branch = a * (Omega_bar_ * Fa_star);
    
  } else if (phase_ == IN_CONTACT) {
    force_branch = Vector6d::Zero();
    active_branch = Omega_bar_ * Fa_star;
    
  } else {
    force_branch = Omega_bar_ * Fs_star;
    active_branch = Vector6d::Zero();
  }

  // ---------------------------------------------------------
  // Block 5: Final Torque Assembly
  // ---------------------------------------------------------
  Vector6d F = Lambda_r0 * (Omega_ * Fm_star + force_branch + Frs_star) + active_branch;
  Vector7d Gamma_s = computeGammaS(A);

  return J0.transpose() * F + Gamma_s + b + g;
}


// ============================================================================
// 11. Safety utilities
// Purpose: Provide limits and validation to prevent unsafe hardware behavior.
// ============================================================================

/*
 * Clamps torque changes to respect maximum allowable torque derivatives.
 * Inputs: tau_d (Target torques), tau_prev (Previous torques), max_delta (Maximum step limit).
 * Outputs: Vector7d (Saturated safe torques).
 * Side effects: None.
 */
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

/*
 * Validates that all elements of a 7D vector are finite.
 * Inputs: v (Vector7d).
 * Outputs: bool (True if strictly finite).
 * Side effects: None.
 */
bool HybridForceMotionController::allFinite(const Vector7d& v)
{
  for (int i = 0; i < v.size(); ++i) {
    if (!std::isfinite(v(i))) return false;
  }
  return true;
}

/*
 * Validates that all elements of a 6D vector are finite.
 * Inputs: v (Vector6d).
 * Outputs: bool (True if strictly finite).
 * Side effects: None.
 */
bool HybridForceMotionController::allFinite6(const Vector6d& v)
{
  for (int i = 0; i < v.size(); ++i) {
    if (!std::isfinite(v(i))) return false;
  }
  return true;
}

/*
 * Constrains a 3D position vector into the globally defined safe bounding box.
 * Inputs: p (Pose position vector to be constrained).
 * Outputs: None.
 * Side effects: Modifies input vector `p` in-place.
 */
void HybridForceMotionController::clampToWorkspace(Eigen::Vector3d& p) const
{
  p = p.cwiseMax(workspace_min_).cwiseMin(workspace_max_);
}


// ============================================================================
// 12. ROS callbacks
// Purpose: Handle external subscription events for wrenches, poses, and config strings.
// ============================================================================

/*
 * Receives force-torque sensor data, populates wrench structures, and updates filter state.
 * Inputs: msg (WrenchStamped ROS message).
 * Outputs: None.
 * Side effects: Locks wrench_mutex_. Updates wrench_meas_, wrench_filtered_, last_wrench_time_.
 */
void HybridForceMotionController::wrenchCallback(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
{
  if (!msg) return;
  double alpha;
  { 
    std::lock_guard<std::mutex> lock(params_mutex_); 
    alpha = wrench_filter_alpha_; 
  }

  std::lock_guard<std::mutex> lock(wrench_mutex_);
  wrench_meas_(0) = msg->wrench.force.x;
  wrench_meas_(1) = msg->wrench.force.y;
  wrench_meas_(2) = msg->wrench.force.z;
  wrench_meas_(3) = msg->wrench.torque.x;
  wrench_meas_(4) = msg->wrench.torque.y;
  wrench_meas_(5) = msg->wrench.torque.z;

  if (allFinite6(wrench_meas_)) {
    if (!wrench_received_once_) {
      wrench_filtered_ = wrench_meas_;
    } else {
      wrench_filtered_ = (1.0 - alpha) * wrench_filtered_ + alpha * wrench_meas_;
    }
    last_wrench_time_ = std::chrono::steady_clock::now();
    wrench_received_once_ = true;
    wrench_stale_ = false;
  }
}

/*
 * Captures external setpoint pose commands.
 * Inputs: msg (PoseStamped ROS message).
 * Outputs: None.
 * Side effects: Updates p_d_ and R_d_ safely.
 */
void HybridForceMotionController::commandCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!msg) return;
  
  Eigen::Vector3d p(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
  if (!p.allFinite()) {
    RCLCPP_WARN(get_node()->get_logger(), "commandCallback: non-finite position, ignoring.");
    return;
  }
  
  Eigen::Vector3d p_clamped = p;
  clampToWorkspace(p_clamped);
  if ((p_clamped - p).norm() > 1e-6) {
    RCLCPP_WARN(get_node()->get_logger(),
                "commandCallback: requested pose (%.3f, %.3f, %.3f) outside workspace box, clamped to (%.3f, %.3f, %.3f).",
                p.x(), p.y(), p.z(), p_clamped.x(), p_clamped.y(), p_clamped.z());
  }
  
  p_d_ = p_clamped;

  Eigen::Quaterniond q(msg->pose.orientation.w, msg->pose.orientation.x,
                       msg->pose.orientation.y, msg->pose.orientation.z);
  if (std::abs(q.norm() - 1.0) > 0.2 || !q.coeffs().allFinite()) {
    RCLCPP_WARN(get_node()->get_logger(), "commandCallback: degenerate orientation quaternion, ignoring pose update.");
    return;
  }
  
  q.normalize();
  R_d_ = q;
}

/*
 * Captures custom string configurations (e.g., phase transition triggers).
 * Inputs: msg (String ROS message).
 * Outputs: None.
 * Side effects: Can override phase_, reset timers, or update target forces dynamically.
 */
void HybridForceMotionController::configCallback(const std_msgs::msg::String::SharedPtr msg)
{
  if (!msg) return;
  const std::string cmd = msg->data;
  
  if (cmd == "approach") {
    if (phase_ == FREE_MOTION) { 
      phase_ = APPROACHING_SURFACE; 
      approach_elapsed_ = 0.0; 
    }
    return;
  }
  
  if (cmd == "retract") {
    phase_ = FREE_MOTION;
    approach_elapsed_ = 0.0;
    contact_debounce_elapsed_ = 0.0;
    return;
  }
  
  if (cmd.rfind("force_z:", 0) == 0) {
    try {
      double fz = std::stod(cmd.substr(8));
      f_d_(2) = fz;
    } catch (...) {}
    return;
  }
  
  RCLCPP_WARN(get_node()->get_logger(), "Unknown config command: %s", cmd.c_str());
}


// ============================================================================
// 13. Runtime parameter callbacks
// Purpose: Enable online tuning of controller gains and logic thresholds safely.
// ============================================================================

/*
 * Handles asynchronous ROS parameter change requests.
 * Inputs: parameters (List of modified ROS parameters).
 * Outputs: SetParametersResult (Success boolean and reason string).
 * Side effects: Validates constraints strictly. Modifies controller behavior variables on success.
 */
rcl_interfaces::msg::SetParametersResult
HybridForceMotionController::parametersCallback(const std::vector<rclcpp::Parameter>& parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  
  std::lock_guard<std::mutex> lock(params_mutex_);
  auto logger = get_node()->get_logger();

  for (const auto& p : parameters) {
    const std::string& name = p.get_name();
    
    if (name == "k_p_motion") {
      Matrix6d M;
      if (!fillDiag6(p.as_double_array(), M, "k_p_motion", logger) || !diagNonNegative(M)) { 
        result.successful = false; 
        result.reason = "k_p_motion invalid or negative"; 
      } else k_p_motion_ = M;
    } 
    else if (name == "k_v_motion") {
      Matrix6d M;
      if (!fillDiag6(p.as_double_array(), M, "k_v_motion", logger) || !diagNonNegative(M)) { 
        result.successful = false; 
        result.reason = "k_v_motion invalid or negative"; 
      } else k_v_motion_ = M;
    } 
    else if (name == "k_v_force") {
      Matrix6d M;
      if (!fillDiag6(p.as_double_array(), M, "k_v_force", logger) || !diagNonNegative(M)) { 
        result.successful = false; 
        result.reason = "k_v_force invalid or negative"; 
      } else k_v_force_ = M;
    } 
    else if (name == "k_fp") {
      Matrix6d M;
      if (!fillDiag6(p.as_double_array(), M, "k_fp", logger) || !diagNonNegative(M)) { 
        result.successful = false; 
        result.reason = "k_fp invalid or negative"; 
      } else k_fp_ = M;
    } 
    else if (name == "k_fi") {
      Matrix6d M;
      if (!fillDiag6(p.as_double_array(), M, "k_fi", logger) || !diagNonNegative(M)) { 
        result.successful = false; 
        result.reason = "k_fi invalid or negative"; 
      } else k_fi_ = M;
    }
    else if (name == "lambda_damping_min") { 
      double v = p.as_double(); 
      if (v < 0) result.successful = false; else lambda_damping_min_ = v; 
    }
    else if (name == "lambda_damping_max") { 
      double v = p.as_double(); 
      if (v < lambda_damping_min_) result.successful = false; else lambda_damping_max_ = v; 
    }
    else if (name == "sigma_min_warn") {
      sigma_min_warn_ = p.as_double();
    }
    else if (name == "sigma_min_critical") {
      sigma_min_critical_ = p.as_double();
    }
    else if (name == "contact_threshold") { 
      double v = p.as_double(); 
      if (v < 0) result.successful = false; else contact_threshold_ = v; 
    }
    else if (name == "delta_tau_max") {
      k_delta_tau_max_ = std::max(0.1, p.as_double());
    }
    else if (name == "velocity_filter_alpha") {
      velocity_filter_alpha_ = std::clamp(p.as_double(), 0.0, 1.0);
    }
    else if (name == "k_vq") { 
      double v = p.as_double(); 
      if (v < 0) result.successful = false; else k_vq_ = v; 
    }
    else if (name == "contact_debounce_time") {
      contact_debounce_time_ = std::max(0.0, p.as_double());
    }
    else if (name == "release_debounce_time") {
      release_debounce_time_ = std::max(0.0, p.as_double());
    }
    else if (name == "impact_blend_duration") {
      impact_blend_duration_ = std::max(0.0, p.as_double());
    }
    else if (name == "approach_timeout") {
      approach_timeout_ = std::max(0.0, p.as_double());
    }
    else if (name == "wrench_filter_alpha") {
      wrench_filter_alpha_ = std::clamp(p.as_double(), 0.0, 1.0);
    }
    else if (name == "wrench_timeout") {
      wrench_timeout_ = std::max(0.0, p.as_double());
    }
    else if (name == "max_force_error") {
      max_force_error_ = std::max(0.0, p.as_double());
    }
  }
  
  return result;
}

}  // namespace iitgn_controllers


// ============================================================================
// 14. Plugin export
// Purpose: Expose the controller class dynamically to ROS2 Pluginlib.
// ============================================================================
PLUGINLIB_EXPORT_CLASS(iitgn_controllers::HybridForceMotionController,
                       controller_interface::ControllerInterface)

}