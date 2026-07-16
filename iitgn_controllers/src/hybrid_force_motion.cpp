#include <iitgn_controllers/hybrid_force_motion.hpp>
#include <iitgn_controllers/robot_utils.hpp>
#include "franka_msgs/msg/franka_robot_state.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <exception>
#include <string>
#include <vector>

namespace iitgn_controllers {

void HybridForceMotionController::commandCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  Eigen::Vector3d p(
      msg->pose.position.x,
      msg->pose.position.y,
      msg->pose.position.z);

  if (!p.allFinite()) {
    return;
  }

  p = p.cwiseMax(workspace_min_).cwiseMin(workspace_max_);
  { std::lock_guard<std::mutex> lock(setpoint_mutex_); p_d_ = p; }

  Eigen::Quaterniond q(
      msg->pose.orientation.w,
      msg->pose.orientation.x,
      msg->pose.orientation.y,
      msg->pose.orientation.z);

  if (!q.coeffs().allFinite() || q.norm() < 1e-6) {
    return;
  }

  q.normalize();
  { std::lock_guard<std::mutex> lock(setpoint_mutex_); R_d_ = q; }
}

void HybridForceMotionController::configCallback(
    const std_msgs::msg::String::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  const std::string& cmd = msg->data;

  if (cmd == "approach" || cmd == "mode:approach") {
    phase_ = APPROACHING_SURFACE;
    approach_elapsed_ = 0.0;
    contact_debounce_elapsed_ = 0.0;
    release_debounce_elapsed_ = 0.0;
    force_error_integral_.setZero();
    RCLCPP_INFO(get_node()->get_logger(), "Hybrid mode command: APPROACHING_SURFACE");
    return;
  }

  if (cmd == "retract" || cmd == "free" || cmd == "mode:free") {
    phase_ = FREE_MOTION;
    approach_elapsed_ = 0.0;
    contact_debounce_elapsed_ = 0.0;
    release_debounce_elapsed_ = 0.0;
    force_error_integral_.setZero();
    RCLCPP_INFO(get_node()->get_logger(), "Hybrid mode command: FREE_MOTION");
    return;
  }

  if (cmd == "contact" || cmd == "in_contact" || cmd == "mode:contact") {
    phase_ = IN_CONTACT;
    approach_elapsed_ = 0.0;
    contact_debounce_elapsed_ = 0.0;
    release_debounce_elapsed_ = 0.0;
    force_error_integral_.setZero();
    RCLCPP_WARN(get_node()->get_logger(),
                "Hybrid mode command forced IN_CONTACT. Use only after physical contact is established.");
    return;
  }

  if (cmd.rfind("force_z:", 0) == 0) {
    try {
      const double fz = std::stod(cmd.substr(8));
      { std::lock_guard<std::mutex> lock(setpoint_mutex_); f_d_(2) = fz; }
      RCLCPP_INFO(get_node()->get_logger(), "Hybrid force command: f_d_z=%.3f", fz);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_node()->get_logger(), "Invalid force_z command '%s': %s", cmd.c_str(), e.what());
    }
    return;
  }

  RCLCPP_WARN(get_node()->get_logger(), "Unknown hybrid config command: '%s'", cmd.c_str());
}

  // ---------------------------------------------------------
  // 1. Interface Configurations (Hardware connections)
  // ---------------------------------------------------------

  controller_interface::InterfaceConfiguration HybridForceMotionController::command_interface_configuration() const
  {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (int i = 1; i <= num_joints; ++i) {
        config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
  }
  controller_interface::InterfaceConfiguration HybridForceMotionController::state_interface_configuration() const
  {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    // Cartesian pose 
    for (const auto& n : franka_cartesian_pose_->get_state_interface_names()) {
        config.names.push_back(n);
    }
    // Joint position/velocity (for q_, dq_)
    for (int i = 1; i <= num_joints; ++i) {
        config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
    }
    for (int i = 1; i <= num_joints; ++i) {
        config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
    }
    // Dynamics model: J0, A, b, g 
    for (const auto& n : franka_robot_model_->get_state_interface_names()) {
        config.names.push_back(n);
    }
    // force measurement 
    for (const auto& n : franka_robot_state_->get_state_interface_names()) {
        config.names.push_back(n);
    }

    return config;
  }

  // ---------------------------------------------------------
  // 2. Lifecycle Node Callbacks (State machine)
  // ---------------------------------------------------------

  // auto_declare<T>(name, default_value): parameter called "name" of type "T" and its default value if not set

  controller_interface::CallbackReturn HybridForceMotionController::on_init()
{
    try{
        auto_declare<std::string>("arm_id", "fr3");
        auto_declare<std::string>("command_topic", "/hybrid_command");              //placeholder topics --> changed in YAML file
        auto_declare<std::string>("config_topic", "/hybrid_command_config");
        auto_declare<std::vector<double>>("k_p_motion", {});                        //Gains for PD motion control law used to compute Fm_star
        auto_declare<std::vector<double>>("k_v_motion", {});
        auto_declare<std::vector<double>>("k_v_force", {});                         //velocity gain for damping used in Fs_star
        auto_declare<std::vector<double>>("k_fp", {});                              // Gains for PI force control law to compute Fa_star
        auto_declare<std::vector<double>>("k_fi", {});

        auto_declare<double>("lambda", 5.0);                                          // Damping term for singularities

        auto_declare<double>("contact_threshold", 0.5);                             // -> contact_threshold_, |f_n| (N) above which contact is declared
        auto_declare<double>("contact_release_ratio", 0.3);                         // -> contact_release_ratio_, fraction of contact_threshold_ below which release is declared
        auto_declare<double>("contact_debounce_time", 0.03);                        // -> contact_debounce_time_ (s), force must exceed threshold this long before entering IN_CONTACT
        auto_declare<double>("release_debounce_time", 0.03);                        // -> release_debounce_time_ (s), force must stay below release ratio this long before leaving IN_CONTACT
        auto_declare<double>("approach_timeout", 5.0);                              // -> approach_timeout_ (s), abort APPROACHING_SURFACE back to FREE_MOTION if contact never debounces

        auto_declare<double>("delta_tau_max", 1.0);                                 //Max torque change value per cycle
        auto_declare<double>("velocity_filter_alpha", 0.1);                         // EWMA velocity filtering
        auto_declare<double>("wrench_filter_alpha", 0.2);                            // EWMA wrench filtering
        auto_declare<double>("k_vq", 0.2);                                          // Null space velocity damping gain, used to compute Frs_star
        auto_declare<std::vector<double>>("max_force_error", {30.0,30.0,30.0});                              // -> max_force_error_ (N), clamp on instantaneous force error before it hits the integral term, used in computeFaStar()
        auto_declare<std::vector<double>>("max_torque_error", {5,5,5});
        auto_declare<std::vector<double>>("max_force_I_error", {50,50,50});
        auto_declare<std::vector<double>>("max_torque_I_error", {5,5,5});

        auto_declare<std::vector<double>>("surface_normal", {0.0, 0.0, 1.0});       // unit normal vector
        auto_declare<std::vector<double>>("workspace_min", {-0.75, -0.75, 0.02});  // -> workspace_min_, lower bound box corner, used in clampToWorkspace()  --- Is this really needed?
        auto_declare<std::vector<double>>("workspace_max", {0.75, 0.75, 1.20});    // -> workspace_max_, upper bound box corner, used in clampToWorkspace()
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_node()->get_logger(), "on_init exception: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
}

                                        //// ON_CONFIGURE ////
  controller_interface::CallbackReturn HybridForceMotionController::on_configure(const rclcpp_lifecycle::State&) 
  {
    try{
        auto node = get_node();
        auto logger = node->get_logger();

        arm_id_        = node->get_parameter("arm_id").as_string();
        command_topic_ = node->get_parameter("command_topic").as_string();
        config_topic_  = node->get_parameter("config_topic").as_string();

         // --- [ Matrix and Gain Configuration ] ---
        {
        std::lock_guard<std::mutex> lock(params_mutex_);

        if (!fillDiag6(node->get_parameter("k_p_motion").as_double_array(), k_p_motion_, "k_p_motion", logger))
            return controller_interface::CallbackReturn::FAILURE;
        if (!fillDiag6(node->get_parameter("k_v_motion").as_double_array(), k_v_motion_, "k_v_motion", logger))
            return controller_interface::CallbackReturn::FAILURE;
        if (!fillDiag6(node->get_parameter("k_v_force").as_double_array(), k_v_force_, "k_v_force", logger))
            return controller_interface::CallbackReturn::FAILURE;
        if (!fillDiag6(node->get_parameter("k_fp").as_double_array(), k_fp_, "k_fp", logger))
            return controller_interface::CallbackReturn::FAILURE;
        if (!fillDiag6(node->get_parameter("k_fi").as_double_array(), k_fi_, "k_fi", logger))
            return controller_interface::CallbackReturn::FAILURE;

        if (!diagNonNegative(k_p_motion_) || !diagNonNegative(k_v_motion_) ||
            !diagNonNegative(k_v_force_)  || !diagNonNegative(k_fp_) || !diagNonNegative(k_fi_)) {
            RCLCPP_FATAL(logger, "Negative gain detected in k_p_motion/k_v_motion/k_v_force/k_fp/k_fi — refusing to configure.");
            return controller_interface::CallbackReturn::FAILURE;
        }

        //Scalar parameter initialization
        lambda_                = node->get_parameter("lambda").as_double();
        contact_threshold_     = node->get_parameter("contact_threshold").as_double();
        contact_release_ratio_ = node->get_parameter("contact_release_ratio").as_double();
        k_delta_tau_max_       = node->get_parameter("delta_tau_max").as_double();
        velocity_filter_alpha_ = std::clamp(node->get_parameter("velocity_filter_alpha").as_double(), 0.0, 1.0);
        k_vq_                  = node->get_parameter("k_vq").as_double();
        contact_debounce_time_ = node->get_parameter("contact_debounce_time").as_double();
        release_debounce_time_ = node->get_parameter("release_debounce_time").as_double();
        approach_timeout_      = node->get_parameter("approach_timeout").as_double();
        wrench_filter_alpha_   = std::clamp(node->get_parameter("wrench_filter_alpha").as_double(), 0.0, 1.0);
        auto force_err         = node->get_parameter("max_force_error").as_double_array();
        auto torque_err        = node->get_parameter("max_torque_error").as_double_array();
        auto force_I_error     = node->get_parameter("max_force_I_error").as_double_array();
        auto torque_I_error    = node->get_parameter("max_torque_I_error").as_double_array();

        if (force_err.size() != 3 || torque_err.size() != 3 ||
            force_I_error.size() != 3 || torque_I_error.size() != 3) {
        RCLCPP_FATAL(logger,
            "max_force_error, max_torque_error, max_force_I_error, and max_torque_I_error must each have 3 elements.");
        return controller_interface::CallbackReturn::FAILURE;
        }

        max_force_error_ =
            Eigen::Vector3d(force_err[0], force_err[1], force_err[2]);

        max_torque_error_ =
            Eigen::Vector3d(torque_err[0], torque_err[1], torque_err[2]);

        max_force_I_error_ =
            Eigen::Vector3d(force_I_error[0], force_I_error[1], force_I_error[2]);

        max_torque_I_error_ =
            Eigen::Vector3d(torque_I_error[0], torque_I_error[1], torque_I_error[2]);


        if (lambda_ < 0.0 || contact_threshold_ < 0.0 || k_delta_tau_max_ <= 0.0 || k_vq_ < 0.0) {
        RCLCPP_FATAL(logger, "Invalid scalar parameter (negative damping/threshold, or non-positive delta_tau_max) — refusing to configure.");
        return controller_interface::CallbackReturn::FAILURE;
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
    franka_robot_state_ =
    std::make_unique<franka_semantic_components::FrankaRobotState>(
        arm_id_ + "/" + k_robot_state_interface_name,
        "robot_description");
    // --- [ ROS Subscribers and Handlers ] ---
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    
    command_subscriber_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        command_topic_, qos, std::bind(&HybridForceMotionController::commandCallback, this, std::placeholders::_1));

    config_subscriber_ = node->create_subscription<std_msgs::msg::String>(
        config_topic_, rclcpp::QoS(10), std::bind(&HybridForceMotionController::configCallback, this, std::placeholders::_1));

    parameter_callback_handle_ = node->add_on_set_parameters_callback(
        std::bind(&HybridForceMotionController::parametersCallback, this, std::placeholders::_1));

    RCLCPP_INFO(node->get_logger(),
                "HybridForceMotionController configured (force from O_F_ext_hat_K).");

  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_configure exception: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
  }

                                    //// ON_ACTIVATE ////
  controller_interface::CallbackReturn HybridForceMotionController::on_activate(const rclcpp_lifecycle::State&) 
  {
    auto logger = get_node()->get_logger();

    // --- Claim loaned interfaces ---
    const bool pose_ok  = franka_cartesian_pose_->assign_loaned_state_interfaces(state_interfaces_);
    const bool model_ok = franka_robot_model_->assign_loaned_state_interfaces(state_interfaces_);
    const bool state_ok = franka_robot_state_->assign_loaned_state_interfaces(state_interfaces_);

    // Throws error if the above interfaces don't activate
    if (!pose_ok) {
        RCLCPP_ERROR(logger,
                    "HybridForceMotionController: failed to bind FrankaCartesianPoseInterface "
                    "state interfaces. Refusing to activate.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (!model_ok) {
        RCLCPP_ERROR(logger,
                    "HybridForceMotionController: failed to bind FrankaRobotModel "
                    "state interfaces (J0/A/b/g). Refusing to activate.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (!state_ok) {
        RCLCPP_ERROR(logger,
                    "HybridForceMotionController: failed to bind FrankaRobotState state "
                    "interfaces — O_F_ext_hat_K unavailable.");
        return controller_interface::CallbackReturn::ERROR;
    }

    // --- Torque command state ---
    initialization_flag_ = true;     // forces p_d_/R_d_ to snap to current pose on first update() cycle
    tau_J_d_.setZero();              // last commanded torque, used by saturateTorqueRate() rate limiter
    tau_last_safe_.setZero();        // fallback torque for the non-finite-output safety gate

    // --- Filters ---
    dq_filtered_.setZero();          // joint velocity EWMA filter state

    // --- Force control ---
    force_error_integral_.setZero(); // PI integral state (computeFaStar()) — must not carry over between activations

    // --- Contact-phase state machine (two-state: APPROACHING_SURFACE / IN_CONTACT) ---
    phase_ = FREE_MOTION;
    contact_debounce_elapsed_ = 0.0;
    release_debounce_elapsed_ = 0.0;
    approach_elapsed_ = 0.0;

    // --- Force setpoint / measurement storage ---
    f_d_.setZero();
    wrench_meas_.setZero();
    wrench_filtered_.setZero();
    wrench_received_once_ = false;   // next force read snaps the filter instead of ramping from zero

    return controller_interface::CallbackReturn::SUCCESS;

  }
                                    //// ON_DEACTIVATE ////

  controller_interface::CallbackReturn HybridForceMotionController::on_deactivate(const rclcpp_lifecycle::State& previous_state) 
  {
  franka_cartesian_pose_->release_interfaces();
  franka_robot_model_->release_interfaces();
  franka_robot_state_->release_interfaces();
  return controller_interface::CallbackReturn::SUCCESS;
  }

  void HybridForceMotionController::updateExternalWrench()
{
  franka_msgs::msg::FrankaRobotState robot_state_msg;
  if (!franka_robot_state_->get_values_as_message(robot_state_msg)) {
    return;  // interfaces not ready yet this cycle, keep last filtered value
  }

  Vector6d raw;
  raw(0) = robot_state_msg.o_f_ext_hat_k.wrench.force.x;
  raw(1) = robot_state_msg.o_f_ext_hat_k.wrench.force.y;
  raw(2) = robot_state_msg.o_f_ext_hat_k.wrench.force.z;
  raw(3) = robot_state_msg.o_f_ext_hat_k.wrench.torque.x;
  raw(4) = robot_state_msg.o_f_ext_hat_k.wrench.torque.y;
  raw(5) = robot_state_msg.o_f_ext_hat_k.wrench.torque.z;

  double alpha;
  { std::lock_guard<std::mutex> lock(params_mutex_); alpha = wrench_filter_alpha_; }

  std::lock_guard<std::mutex> lock(wrench_mutex_);
  if (allFinite6(raw)) {
    wrench_meas_ = raw;
    if (!wrench_received_once_) {
      wrench_filtered_ = raw;
    } else {
      wrench_filtered_ = (1.0 - alpha) * wrench_filtered_ + alpha * raw;
    }
    wrench_received_once_ = true;
  }
}

  // ---------------------------------------------------------
  // 3. The Real-Time Loop
  // ---------------------------------------------------------
  controller_interface::return_type HybridForceMotionController::update(const rclcpp::Time& time, const rclcpp::Duration& period) 
  {
    const double dt = std::max(period.seconds(), 10e-6);

    // Kinematic updates
    updateJointStates();

    double alpha;
    { std::lock_guard<std::mutex> lock(params_mutex_); alpha = velocity_filter_alpha_; }
    applyVelocityFilter(alpha);

    updateKinematicsCache();   // caches J0_

    if (initialization_flag_) {
        auto [ori, pos] = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
        {
          std::lock_guard<std::mutex> lock(setpoint_mutex_);
          p_d_ = pos; 
          R_d_ = ori; 
          dp_d_.setZero(); 
          ddp_d_.setZero();
        }
        initialization_flag_ = false;
    }

    // update wrench
    updateExternalWrench();

    // phase and subspace
    updateContactPhase(dt);
    Omega_ = computeOmega();
    Omega_bar_ = Matrix6d::Identity() - Omega_;

    // Compute Torque
    Vector7d tau_d = calculateHybridTorques(dt);
    if (!allFinite(tau_d)) {
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                            "HybridForceMotionController: non-finite torque computed, "
                            "holding last safe command.");
        tau_d = tau_last_safe_;
    }

    tau_d = saturateTorqueRate(tau_d,tau_J_d_, k_delta_tau_max_);
    tau_J_d_ = tau_d;

    // command dispatch

    for (int i = 0; i < num_joints; ++i) {
        tau_d(i) = std::clamp(tau_d(i), -max_torques_[i], max_torques_[i]);
        command_interfaces_[i].set_value(tau_d(i));
    }

    tau_last_safe_ = tau_d;
    return controller_interface::return_type::OK;

  }

  Vector7d HybridForceMotionController::calculateHybridTorques(double dt)
{
  const Jacobian6x7& J0 = J0_;

  std::array<double, 49> mass_array = franka_robot_model_->getMassMatrix();
  Eigen::Map<Matrix7d> A(mass_array.data());

  std::array<double, 7> coriolis_array = franka_robot_model_->getCoriolisForceVector();
  Eigen::Map<Vector7d> coriolis(coriolis_array.data());

  std::array<double, 7> gravity_array = franka_robot_model_->getGravityForceVector();
  Eigen::Map<Vector7d> gravity(gravity_array.data());

  Matrix6d Lambda0 = computeLambda0(J0, A);

  Vector6d Fm_star = computeFmStar(J0);
  Vector6d Fs_star = computeFsStar(J0);
  Vector6d Fa_star = computeFaStar(dt);
  Vector6d Frs_star = computeFrsStar(J0);
  Vector7d tau_s = computeTauS(A);

  Vector6d force_branch = Vector6d::Zero();
  Vector6d active_force_branch = Vector6d::Zero();

  Vector6d F_task =
      Lambda0 * (Omega_ * Fm_star + Omega_bar_ * Fs_star + Frs_star) + Omega_bar_ * Fa_star;

    return J0.transpose() * F_task + tau_s + coriolis + gravity;
  }

  void HybridForceMotionController::updateJointStates()
    {
    constexpr int kPoseOffset = 16, kVelOffset = 23;
    for (int i = 0; i < num_joints; ++i) {
        q_(i)  = state_interfaces_.at(kPoseOffset + i).get_value();
        dq_(i) = state_interfaces_.at(kVelOffset + i).get_value();
    }
    }
  void HybridForceMotionController::applyVelocityFilter(double alpha)
    {
    alpha = std::clamp(alpha, 0.0, 1.0);
    dq_filtered_ = (1.0 - alpha) * dq_filtered_ + alpha * dq_;
    }

// Fetches basic jacobian once per cycle and caches
  void HybridForceMotionController::updateKinematicsCache()
    {
    std::array<double, 42> J0_arr = franka_robot_model_->getZeroJacobian(franka::Frame::kEndEffector);
    J0_ = Eigen::Map<Jacobian6x7>(J0_arr.data());
    }

  // computes the normal force : f_n = n^T * F
  double HybridForceMotionController::computeNormalForce() const
    {
    Eigen::Vector3d f;
    { std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(wrench_mutex_)); f = wrench_filtered_.head<3>(); }
    return surface_normal_.dot(f);
    }
  double HybridForceMotionController::computeNormalVelocity() const
    {
    Vector6d cart_vel = J0_ * dq_filtered_;
    return surface_normal_.dot(cart_vel.head<3>());
    }

//  Contact detection and updating the contact phase
 void HybridForceMotionController::updateContactPhase(double dt)
 {
    double threshold, release_ratio, debounce_t, release_t, timeout_t;
    {
        std::lock_guard<std::mutex> lock(params_mutex_);
        threshold = contact_threshold_;
        release_ratio = contact_release_ratio_;
        debounce_t = contact_debounce_time_;
        release_t = release_debounce_time_;
        timeout_t = approach_timeout_;
    }

	    const double f_n = computeNormalForce();
	    const bool force_says_contact = std::abs(f_n) >= threshold;
	    const bool force_says_release = std::abs(f_n) <= release_ratio * threshold;

    switch (phase_) {
	        case FREE_MOTION:
	            approach_elapsed_ = 0.0;
	            contact_debounce_elapsed_ = 0.0;
	            release_debounce_elapsed_ = 0.0;

	            break;

	        case APPROACHING_SURFACE:
	            approach_elapsed_ += dt;
	            if (force_says_contact) {
	                contact_debounce_elapsed_ += dt;
	                if (contact_debounce_elapsed_ >= debounce_t) {
	                phase_ = IN_CONTACT;
	                approach_elapsed_ = 0.0;
	                release_debounce_elapsed_ = 0.0;
	                force_error_integral_.setZero();   // fresh integral state entering contact
	                RCLCPP_INFO(get_node()->get_logger(),
	                            "Hybrid contact detected: |f_n|=%.3f >= %.3f, switching to IN_CONTACT.",
	                            std::abs(f_n), threshold);
	                }
	            } else {
	                contact_debounce_elapsed_ = 0.0;
	            }
	            if (timeout_t > 0.0 && approach_elapsed_ > timeout_t) {
	                RCLCPP_WARN(get_node()->get_logger(),
	                            "HybridForceMotionController: approach timed out after %.2f s, aborting to FREE_MOTION.",
	                            approach_elapsed_);
	                phase_ = FREE_MOTION;
	                approach_elapsed_ = 0.0;
	                contact_debounce_elapsed_ = 0.0;
	                release_debounce_elapsed_ = 0.0;
	            }
	            break;

	        case IN_CONTACT:
	            if (force_says_release) {
	                release_debounce_elapsed_ += dt;
	                if (release_debounce_elapsed_ >= release_t) {
	                phase_ = APPROACHING_SURFACE;
	                approach_elapsed_ = 0.0;
	                contact_debounce_elapsed_ = 0.0;
	                release_debounce_elapsed_ = 0.0;
	                force_error_integral_.setZero();
	                RCLCPP_WARN(get_node()->get_logger(),
	                            "Hybrid contact released: |f_n|=%.3f <= %.3f, switching to APPROACHING_SURFACE.",
	                            std::abs(f_n), release_ratio * threshold);
	                }
	            } else {
	                release_debounce_elapsed_ = 0.0;
	            }
            break;

    }

// Selection matrix is not formed as shown in khatib paper rather the free and constrained axes are defined
 }

 Matrix6d HybridForceMotionController::computeLambda0(
    const Jacobian6x7& J0,
    const Matrix7d& A) const
{
  Eigen::LDLT<Matrix7d> A_ldlt(A);
  Matrix6d lambda_inv = J0 * A_ldlt.solve(J0.transpose());
  lambda_inv += lambda_ * Matrix6d::Identity();

  Eigen::LDLT<Matrix6d> lambda_ldlt(lambda_inv);
  return lambda_ldlt.solve(Matrix6d::Identity());
}

  Matrix6d HybridForceMotionController::computeOmega() const
    {
    Matrix6d Omega = Matrix6d::Identity();
    if (phase_ == APPROACHING_SURFACE || phase_ == IN_CONTACT) {
        for (int i = 0; i < 6; ++i) if (constrained_axes_[i]) Omega(i,i) = 0.0;             // constrained_axes - a boolean array, if motion is constrained in z if condition is true 
    }
    return Omega;
    }
 // ============================================================================
// computeOrientationError()
// Rodrigues cross-product orientation error delta_phi (Section IV/V
// derivation): 0.5*(n x n_d + s x s_d + a x a_d) using rotation matrix
// columns. Never uses phi - phi_d directly (not a valid vector subtraction
// for orientation).
// ============================================================================
 Vector6d HybridForceMotionController::computeOrientationError() const
 {
   auto [ori, pos] = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
   Eigen::Quaterniond q_d;
   { std::lock_guard<std::mutex> lock(setpoint_mutex_); q_d = R_d_; }
   if (ori.coeffs().dot(q_d.coeffs()) < 0.0) q_d.coeffs() = -q_d.coeffs();
   Eigen::Matrix3d R = ori.toRotationMatrix();
   Eigen::Matrix3d Rd = q_d.toRotationMatrix();
   Vector6d err = Vector6d::Zero();
   err.tail<3>() = 0.5 * (R.col(0).cross(Rd.col(0)) + R.col(1).cross(Rd.col(1)) + R.col(2).cross(Rd.col(2)));
   return err;
 }

 Vector6d HybridForceMotionController::computeFrsStar(const Jacobian6x7& J0) const
{
  double k_vq;
  {
    std::lock_guard<std::mutex> lock(params_mutex_);
    k_vq = k_vq_;
  }

  const Vector6d x_dot = J0 * dq_filtered_;
  return k_vq * x_dot;
}
 // computeFmStar()
 // Eq (31): F_m* = I_m0*ddx_d - kp*(x-x_d) - kv*(xdot-xdot_d). Translational
 Vector6d HybridForceMotionController::computeFmStar(const Jacobian6x7& J0) const
    {
    auto [ori, pos] = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
    Vector6d cart_vel = J0 * dq_filtered_;
    Eigen::Vector3d dp = cart_vel.head<3>();
    Eigen::Vector3d omega_meas = cart_vel.tail<3>();

    Matrix6d kp, kv;
    { std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); kp = k_p_motion_; kv = k_v_motion_; }
    Eigen::Vector3d p_d_local, dp_d_local, ddp_d_local;
    { std::lock_guard<std::mutex> lock(setpoint_mutex_); p_d_local = p_d_; dp_d_local = dp_d_; ddp_d_local = ddp_d_; }
    
    Vector6d Fm = Vector6d::Zero();
    Fm.head<3>() = -kv.block<3,3>(0,0) * (dp - dp_d_local) - kp.block<3,3>(0,0) * (pos - p_d_local) + ddp_d_local;

    // tau_m_star = w_dot + kp_tau*del_phi - kv_tau*(w - w_d)
    Vector6d err = computeOrientationError();
    Fm.tail<3>() = -kv.block<3,3>(3,3) * (omega_meas - omega_d_) - kp.block<3,3>(3,3) * err.tail<3>() + domega_d_;
    return Fm;
    }
// cartesian velocity damping during approach phase using Fs_star
 Vector6d HybridForceMotionController::computeFsStar(const Jacobian6x7& J0) const
    {
    Vector6d cart_vel = J0 * dq_filtered_;                      // x_dot
    Matrix6d kvf;
    { std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); kvf = k_v_force_; }
    return -kvf * cart_vel;
    }
// PI force-error control using Fa_star
 Vector6d HybridForceMotionController::computeFaStar(double dt)
    {
    Vector6d wrench;
    { std::lock_guard<std::mutex> lock(wrench_mutex_); wrench = wrench_filtered_; }
    Vector6d f_d;
    { std::lock_guard<std::mutex> lock(setpoint_mutex_); f_d = f_d_; }

    Vector6d error = f_d - wrench;
    error.head<3>() = error.head<3>().cwiseMax(-max_force_error_).cwiseMin(max_force_error_);
    error.tail<3>() = error.tail<3>().cwiseMax(-max_torque_error_).cwiseMin(max_torque_error_);

    Matrix6d kfp, kfi;
    { std::lock_guard<std::mutex> lock(params_mutex_); kfp = k_fp_; kfi = k_fi_; }

	        if (phase_ == IN_CONTACT) {
	            force_error_integral_ += error * dt;
	            force_error_integral_.head<3>() =
	                force_error_integral_.head<3>().cwiseMax(-max_force_I_error_).cwiseMin(max_force_I_error_);
	            force_error_integral_.tail<3>() =
	                force_error_integral_.tail<3>().cwiseMax(-max_torque_I_error_).cwiseMin(max_torque_I_error_);
	        } else {
	            force_error_integral_.setZero();
	        }
	    

	    return kfp * error + kfi * force_error_integral_;
    }
 // ============================================================================
// computeTauS()
// Eq (64): TauS = -k_vq*A(q)*qdot — A-weighted raw joint damping, the
// ============================================================================
 Vector7d HybridForceMotionController::computeTauS(const Matrix7d& A) const
    {
    double k_vq;
    { std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(params_mutex_)); k_vq = k_vq_; }
    return -k_vq * A * dq_filtered_;
    }

bool HybridForceMotionController::fillDiag6(
    const std::vector<double>& vec,
    Eigen::Matrix<double, 6, 6>& mat,
    const std::string& name,
    const rclcpp::Logger& logger)
{
    if (vec.size() != 6) {
        RCLCPP_FATAL(logger, "Parameter '%s' must have exactly 6 elements.", name.c_str());
        return false;
    }
    mat = Eigen::Matrix<double, 6, 6>::Zero();
    for (size_t i = 0; i < 6; ++i) {
        mat(i, i) = vec[i];
    }
    return true;
}

bool HybridForceMotionController::diagNonNegative(const Eigen::Matrix<double, 6, 6>& mat)
{
    for (int i = 0; i < 6; ++i) {
        if (mat(i, i) < 0.0) {
            return false;
        }
    }
    return true;
}

bool HybridForceMotionController::allFinite(const Vector7d& v)
{
  return v.allFinite();
}

bool HybridForceMotionController::allFinite6(const Vector6d& v)
{
  return v.allFinite();
}

rcl_interfaces::msg::SetParametersResult HybridForceMotionController::parametersCallback(
    const std::vector<rclcpp::Parameter>& parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  std::lock_guard<std::mutex> lock(params_mutex_);
  const auto logger = get_node()->get_logger();

  for (const auto& parameter : parameters) {
    const std::string& name = parameter.get_name();

    if (name == "k_p_motion" || name == "k_v_motion" || name == "k_v_force" ||
        name == "k_fp" || name == "k_fi") {
      Matrix6d gains;
      if (!fillDiag6(parameter.as_double_array(), gains, name, logger) || !diagNonNegative(gains)) {
        result.successful = false;
        result.reason = name + " must be a 6-element non-negative diagonal.";
        return result;
      }

      if (name == "k_p_motion") {
        k_p_motion_ = gains;
      } else if (name == "k_v_motion") {
        k_v_motion_ = gains;
      } else if (name == "k_v_force") {
        k_v_force_ = gains;
      } else if (name == "k_fp") {
        k_fp_ = gains;
      } else {
        k_fi_ = gains;
      }
    } else if (name == "lambda") {
      const double value = parameter.as_double();
      if (value < 0.0) {
        result.successful = false;
        result.reason = "lambda must be non-negative.";
        return result;
      }
      lambda_ = value;
    } else if (name == "contact_threshold") {
      const double value = parameter.as_double();
      if (value <= 0.0) {
        result.successful = false;
        result.reason = "contact_threshold must be positive.";
        return result;
      }
      contact_threshold_ = value;
    } else if (name == "contact_release_ratio") {
      const double value = parameter.as_double();
      if (value < 0.0 || value >= 1.0) {
        result.successful = false;
        result.reason = "contact_release_ratio must be in [0, 1).";
        return result;
      }
      contact_release_ratio_ = value;
    } else if (name == "contact_debounce_time") {
      contact_debounce_time_ = std::max(0.0, parameter.as_double());
    } else if (name == "release_debounce_time") {
      release_debounce_time_ = std::max(0.0, parameter.as_double());
    } else if (name == "approach_timeout") {
      approach_timeout_ = std::max(0.0, parameter.as_double());
    } else if (name == "delta_tau_max") {
      k_delta_tau_max_ = std::max(1e-6, parameter.as_double());
    } else if (name == "velocity_filter_alpha") {
      velocity_filter_alpha_ = std::clamp(parameter.as_double(), 0.0, 1.0);
    } else if (name == "wrench_filter_alpha") {
      wrench_filter_alpha_ = std::clamp(parameter.as_double(), 0.0, 1.0);
    } else if (name == "k_vq") {
      const double value = parameter.as_double();
      if (value < 0.0) {
        result.successful = false;
        result.reason = "k_vq must be non-negative.";
        return result;
      }
      k_vq_ = value;
    }
  }

  return result;
}

Vector7d HybridForceMotionController::saturateTorqueRate(
    const Vector7d& tau_target,
    const Vector7d& tau_prev,
    double delta_tau_max)
{
  Vector7d out;
  for (int i = 0; i < num_joints; ++i) {
    const double diff = tau_target(i) - tau_prev(i);
    out(i) = tau_prev(i) + std::clamp(diff, -delta_tau_max, delta_tau_max);
  }
  return out;
}
} //namespace iitgn_controllers

PLUGINLIB_EXPORT_CLASS(
    iitgn_controllers::HybridForceMotionController,
    controller_interface::ControllerInterface)
