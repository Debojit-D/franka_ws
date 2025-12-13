// impedance_controller.cpp

#include <iitgn_controllers/impedance_controller.hpp>
#include <iitgn_controllers/robot_utils.hpp>

#include <algorithm>   // std::clamp
#include <cassert>
#include <cmath>
#include <exception>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace iitgn_controllers {

// ------------------------------------------------------------
// Robust read of target_position parameter
// Behavior:
//   - if param missing / wrong type / wrong size -> treat as "unset" (empty vector)
//   - if param equals [NaN, NaN, ..., NaN]      -> treat as "unset"
//   - else if size == num_joints                -> accept it
// ------------------------------------------------------------
bool ImpedanceController::readTargetPositionParamRobust_() {
  target_position_.clear();

  if (!get_node()->has_parameter("target_position")) {
    // Should not happen because of auto_declare, but be defensive.
    RCLCPP_WARN(get_node()->get_logger(),
                "target_position not declared. Will use current pose on activate.");
    return true;
  }

  rclcpp::Parameter p;
  if (!get_node()->get_parameter("target_position", p)) {
    // Can't fetch -> treat as unset
    target_position_.clear();
    return true;
  }

  if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
    RCLCPP_WARN(get_node()->get_logger(),
                "target_position has wrong type (%d). Will use current pose on activate.",
                static_cast<int>(p.get_type()));
    target_position_.clear();
    return true;
  }

  const auto v = p.as_double_array();

  if (v.size() != static_cast<size_t>(num_joints)) {
    // Do NOT accept empty array as "unset" here; empty array in YAML is a known trap.
    RCLCPP_WARN(get_node()->get_logger(),
                "target_position must have %d elements or be omitted. Got %zu. Using current pose on activate.",
                num_joints, v.size());
    target_position_.clear();
    return true;
  }

  // Sentinel check: all NaN => unset
  bool all_nan = true;
  for (double x : v) {
    if (!std::isnan(x)) { all_nan = false; break; }
  }
  if (all_nan) {
    target_position_.clear();
    RCLCPP_INFO(get_node()->get_logger(),
                "target_position left at default (NaNs). Will use current pose on activate.");
    return true;
  }

  // Normal valid target
  target_position_.assign(v.begin(), v.end());
  return true;
}

controller_interface::InterfaceConfiguration
ImpedanceController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
ImpedanceController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  }
  return config;
}

controller_interface::return_type ImpedanceController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& period) {

  elapsed_time_step_ = period.seconds();

  updateJointStates();
  elapsed_time_ += elapsed_time_step_;

  calculateDesiredTrajectory();

  applyVelocityFilter(velocity_filter_alpha_);

  Vector7d tau_d = calculateImpedanceTorques();

  for (int i = 0; i < num_joints; ++i) {
    tau_d(i) = std::clamp(tau_d(i), -max_torques[i], max_torques[i]);
    command_interfaces_[i].set_value(tau_d(i));
  }

  return controller_interface::return_type::OK;
}

CallbackReturn ImpedanceController::on_init() {
  try {
    auto_declare<std::string>("arm_id", "fr3");
    auto_declare<std::vector<double>>("k_gains", {});
    auto_declare<std::vector<double>>("d_gains", {});
    auto_declare<std::vector<double>>("m_gains", {});

    // IMPORTANT:
    // Do NOT use empty default {} for target_position.
    // Use a typed sentinel (7x NaN) so it's always a DOUBLE_ARRAY parameter.
    auto_declare<std::vector<double>>(
        "target_position",
        std::vector<double>(num_joints, std::numeric_limits<double>::quiet_NaN()));

    auto_declare<std::string>("impedance_mode", "position_impedance");
    auto_declare<double>("motion_amplitude", 0.5);
    auto_declare<double>("motion_frequency", 0.2);
    auto_declare<double>("compliance_factor", 1.0);
    auto_declare<std::string>("command_topic", "/impedance_command");
    auto_declare<double>("trajectory_duration", 5.0);

    auto_declare<double>("velocity_filter_alpha", 0.1);

    RCLCPP_INFO(get_node()->get_logger(), "IITGN Impedance Controller initialized");
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during init: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn ImpedanceController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  try {
    arm_id_ = get_node()->get_parameter("arm_id").as_string();
    auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
    auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
    auto m_gains = get_node()->get_parameter("m_gains").as_double_array();

    // Robust target_position read
    if (!readTargetPositionParamRobust_()) {
      return CallbackReturn::ERROR;
    }

    std::string mode_str = get_node()->get_parameter("impedance_mode").as_string();
    motion_amplitude_ = get_node()->get_parameter("motion_amplitude").as_double();
    motion_frequency_ = get_node()->get_parameter("motion_frequency").as_double();
    compliance_factor_ = get_node()->get_parameter("compliance_factor").as_double();
    command_topic_ = get_node()->get_parameter("command_topic").as_string();
    trajectory_duration_ = get_node()->get_parameter("trajectory_duration").as_double();
    velocity_filter_alpha_ = get_node()->get_parameter("velocity_filter_alpha").as_double();

    // Validate gains
    if (k_gains.size() != num_joints) {
      RCLCPP_ERROR(get_node()->get_logger(), "k_gains must have %d elements", num_joints);
      return CallbackReturn::ERROR;
    }
    if (d_gains.size() != num_joints) {
      RCLCPP_ERROR(get_node()->get_logger(), "d_gains must have %d elements", num_joints);
      return CallbackReturn::ERROR;
    }
    if (m_gains.size() != num_joints) {
      RCLCPP_ERROR(get_node()->get_logger(), "m_gains must have %d elements", num_joints);
      return CallbackReturn::ERROR;
    }

    {
      std::scoped_lock<std::mutex> lock(gains_mutex_);
      for (int i = 0; i < num_joints; ++i) {
        k_gains_(i) = k_gains[i];
        d_gains_(i) = d_gains[i];
        m_gains_(i) = m_gains[i];
      }
    }

    // Runtime parameter updates
    param_cb_handle_ = get_node()->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;

          bool updated_k = false, updated_d = false, updated_m = false;
          std::vector<double> k_new, d_new, m_new;

          for (const auto& p : params) {
            const auto& name = p.get_name();

            if (name == "k_gains") {
              k_new = p.as_double_array();
              if (k_new.size() != num_joints) {
                result.successful = false;
                result.reason = "k_gains wrong size";
                return result;
              }
              updated_k = true;
            } else if (name == "d_gains") {
              d_new = p.as_double_array();
              if (d_new.size() != num_joints) {
                result.successful = false;
                result.reason = "d_gains wrong size";
                return result;
              }
              updated_d = true;
            } else if (name == "m_gains") {
              m_new = p.as_double_array();
              if (m_new.size() != num_joints) {
                result.successful = false;
                result.reason = "m_gains wrong size";
                return result;
              }
              updated_m = true;
            } else if (name == "velocity_filter_alpha") {
              double a = p.as_double();
              velocity_filter_alpha_ = std::clamp(a, 0.0, 1.0);
            }
          }

          if (updated_k || updated_d || updated_m) {
            std::scoped_lock<std::mutex> lock(gains_mutex_);
            if (updated_k) for (int i = 0; i < num_joints; ++i) k_gains_(i) = k_new[i];
            if (updated_d) for (int i = 0; i < num_joints; ++i) d_gains_(i) = d_new[i];
            if (updated_m) for (int i = 0; i < num_joints; ++i) m_gains_(i) = m_new[i];
          }

          return result;
        });

    // Set impedance mode
    if (mode_str == "position_impedance") {
      impedance_mode_ = POSITION_IMPEDANCE;
    } else if (mode_str == "trajectory_impedance") {
      impedance_mode_ = TRAJECTORY_IMPEDANCE;
    } else if (mode_str == "sinusoidal_impedance") {
      impedance_mode_ = SINUSOIDAL_IMPEDANCE;
    } else if (mode_str == "compliant_motion") {
      impedance_mode_ = COMPLIANT_MOTION;
    } else {
      RCLCPP_WARN(get_node()->get_logger(), "Unknown impedance mode, using position_impedance");
      impedance_mode_ = POSITION_IMPEDANCE;
    }

    // Initialize state variables
    q_.setZero();
    dq_.setZero();
    dq_filtered_.setZero();
    q_desired_.setZero();
    dq_desired_.setZero();
    ddq_desired_.setZero();
    q_target_.setZero();

    // Initialize command flags
    new_command_received_ = false;
    external_command_active_ = false;
    direct_tracking_mode_ = false;

    // Subscribers
    command_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
        command_topic_, 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { this->commandCallback(msg); });

    joint_command_subscriber_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
        command_topic_ + "_joint", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) { this->jointCommandCallback(msg); });

    impedance_config_subscriber_ = get_node()->create_subscription<std_msgs::msg::String>(
        command_topic_ + "_config", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) { this->impedanceConfigCallback(msg); });

    // Get robot description
    auto parameters_client =
        std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "robot_state_publisher");
    parameters_client->wait_for_service();

    auto future = parameters_client->get_parameters({"robot_description"});
    auto result = future.get();
    if (!result.empty()) {
      robot_description_ = result[0].value_to_string();
    } else {
      RCLCPP_WARN(get_node()->get_logger(), "Could not get robot_description");
    }

    RCLCPP_INFO(get_node()->get_logger(), "IITGN Impedance Controller configured successfully");
    RCLCPP_INFO(get_node()->get_logger(), "Impedance mode: %s", mode_str.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Command topic: %s", command_topic_.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "velocity_filter_alpha: %.3f", velocity_filter_alpha_);

  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during configuration: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn ImpedanceController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {

  updateJointStates();
  initial_q_ = q_;

  if (target_position_.size() == static_cast<size_t>(num_joints)) {
    for (int i = 0; i < num_joints; ++i) {
      q_target_(i) = target_position_[i];
    }
  } else {
    q_target_ = q_;  // hold current
  }

  q_desired_ = q_target_;
  dq_desired_.setZero();
  ddq_desired_.setZero();

  dq_filtered_ = dq_;

  elapsed_time_ = 0.0;
  elapsed_time_step_ = 0.0;

  external_trajectory_time_ = 0.0;
  trajectory_start_dq_.setZero();

  new_command_received_ = false;
  external_command_active_ = false;

  RCLCPP_INFO(get_node()->get_logger(), "IITGN Impedance Controller activated");
  return CallbackReturn::SUCCESS;
}

CallbackReturn ImpedanceController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(get_node()->get_logger(), "IITGN Impedance Controller deactivated");
  return CallbackReturn::SUCCESS;
}

void ImpedanceController::updateJointStates() {
  for (int i = 0; i < num_joints; ++i) {
    const auto& position_interface = state_interfaces_.at(2 * i);
    const auto& velocity_interface = state_interfaces_.at(2 * i + 1);

    assert(position_interface.get_interface_name() == "position");
    assert(velocity_interface.get_interface_name() == "velocity");

    q_(i) = position_interface.get_value();
    dq_(i) = velocity_interface.get_value();
  }
}

void ImpedanceController::calculateDesiredTrajectory() {
  if (new_command_received_) {
    processExternalCommand();
    new_command_received_ = false;
  }

  if (external_command_active_) {
    if (direct_tracking_mode_) {
      q_desired_ = external_q_target_;
      dq_desired_ = external_dq_target_;
      ddq_desired_ = external_ddq_target_;

      const double alpha = 0.1;
      static Vector7d q_desired_filtered = q_desired_;
      q_desired_filtered = (1 - alpha) * q_desired_filtered + alpha * q_desired_;
      q_desired_ = q_desired_filtered;
      return;
    } else {
      const double t_normalized = std::min(elapsed_time_ / trajectory_duration_, 1.0);
      const double s = 3 * t_normalized * t_normalized - 2 * t_normalized * t_normalized * t_normalized;
      const double ds_dt = (6 * t_normalized - 6 * t_normalized * t_normalized) / trajectory_duration_;
      const double d2s_dt2 = (6 - 12 * t_normalized) / (trajectory_duration_ * trajectory_duration_);

      const Vector7d position_diff = external_q_target_ - trajectory_start_q_;

      q_desired_ = trajectory_start_q_ + s * position_diff;
      dq_desired_ = trajectory_start_dq_ + ds_dt * position_diff;
      ddq_desired_ = d2s_dt2 * position_diff;

      external_trajectory_time_ += elapsed_time_step_;

      const Vector7d position_error = external_q_target_ - q_;
      if (position_error.norm() < 0.01 && t_normalized >= 1.0) {
        external_command_active_ = false;
        external_trajectory_time_ = 0.0;
        RCLCPP_INFO(get_node()->get_logger(), "External command target reached");
      }
      return;
    }
  }

  switch (impedance_mode_) {
    case POSITION_IMPEDANCE:
      q_desired_ = q_target_;
      dq_desired_.setZero();
      ddq_desired_.setZero();
      break;

    case TRAJECTORY_IMPEDANCE: {
      const double t_normalized = std::min(elapsed_time_ / 5.0, 1.0);
      const double s = 3 * t_normalized * t_normalized - 2 * t_normalized * t_normalized * t_normalized;
      const double ds_dt = (6 * t_normalized - 6 * t_normalized * t_normalized) / 5.0;
      const double d2s_dt2 = (6 - 12 * t_normalized) / 25.0;

      const Vector7d position_diff = q_target_ - initial_q_;
      q_desired_ = initial_q_ + s * position_diff;
      dq_desired_ = ds_dt * position_diff;
      ddq_desired_ = d2s_dt2 * position_diff;
    } break;

    case SINUSOIDAL_IMPEDANCE: {
      const double omega = 2 * M_PI * motion_frequency_;
      const double phase = omega * elapsed_time_;
      const double delta_angle = motion_amplitude_ * (1 - std::cos(phase));
      const double delta_velocity = motion_amplitude_ * omega * std::sin(phase);
      const double delta_acceleration = motion_amplitude_ * omega * omega * std::cos(phase);

      q_desired_ = initial_q_;
      dq_desired_.setZero();
      ddq_desired_.setZero();

      q_desired_(3) += delta_angle;
      q_desired_(4) += delta_angle;
      dq_desired_(3) += delta_velocity;
      dq_desired_(4) += delta_velocity;
      ddq_desired_(3) += delta_acceleration;
      ddq_desired_(4) += delta_acceleration;
    } break;

    case COMPLIANT_MOTION: {
      const Vector7d compliance_offset = compliance_factor_ * 0.1 * dq_filtered_;
      q_desired_ = q_target_ + compliance_offset;
      dq_desired_ = compliance_factor_ * dq_filtered_;
      ddq_desired_.setZero();
    } break;
  }

  if (!validateJointLimits(q_desired_)) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                         "Desired position exceeds joint limits");
  }
}

void ImpedanceController::commandCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  RCLCPP_INFO(get_node()->get_logger(), "Received pose command");
  commanded_pose_ = *msg;
  new_command_received_ = true;
}

void ImpedanceController::jointCommandCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  RCLCPP_INFO(get_node()->get_logger(), "Received joint command");

  if (msg->position.size() != num_joints) {
    RCLCPP_WARN(get_node()->get_logger(), "Joint command size mismatch: expected %d, got %zu",
                num_joints, msg->position.size());
    return;
  }

  for (int i = 0; i < num_joints; ++i) external_q_target_(i) = msg->position[i];

  if (msg->velocity.size() == num_joints) {
    for (int i = 0; i < num_joints; ++i) external_dq_target_(i) = msg->velocity[i];
  } else {
    external_dq_target_.setZero();
  }

  if (msg->effort.size() == num_joints) {
    for (int i = 0; i < num_joints; ++i) external_ddq_target_(i) = msg->effort[i];
  } else {
    external_ddq_target_.setZero();
  }

  if (!msg->name.empty() && msg->name[0] == "direct_track") {
    direct_tracking_mode_ = true;
    RCLCPP_INFO(get_node()->get_logger(), "Direct tracking mode enabled");
  } else {
    direct_tracking_mode_ = false;
  }

  if (validateJointLimits(external_q_target_)) {
    external_command_active_ = true;
    new_command_received_ = true;
    RCLCPP_INFO(get_node()->get_logger(), "Joint command accepted");
  } else {
    RCLCPP_WARN(get_node()->get_logger(), "Joint command rejected: exceeds limits");
  }
}

void ImpedanceController::impedanceConfigCallback(const std_msgs::msg::String::SharedPtr msg) {
  RCLCPP_INFO(get_node()->get_logger(), "Received impedance config: %s", msg->data.c_str());

  const std::string command = msg->data;

  if (command == "stop") {
    external_command_active_ = false;
    direct_tracking_mode_ = false;
    q_target_ = q_;
    RCLCPP_INFO(get_node()->get_logger(), "Emergency stop activated");
    return;
  }

  if (command == "home") {
    external_q_target_ = initial_q_;
    external_dq_target_.setZero();
    external_ddq_target_.setZero();
    external_command_active_ = true;
    direct_tracking_mode_ = false;
    new_command_received_ = true;
    RCLCPP_INFO(get_node()->get_logger(), "Homing command activated");
    return;
  }

  if (command == "direct_tracking_on") {
    direct_tracking_mode_ = true;
    RCLCPP_INFO(get_node()->get_logger(), "Direct tracking mode enabled");
    return;
  }

  if (command == "direct_tracking_off") {
    direct_tracking_mode_ = false;
    RCLCPP_INFO(get_node()->get_logger(), "Direct tracking mode disabled");
    return;
  }

  if (command.rfind("trajectory_duration:", 0) == 0) {
    try {
      const double new_duration = std::stod(command.substr(19));
      trajectory_duration_ = std::max(0.1, new_duration);
      RCLCPP_INFO(get_node()->get_logger(), "Trajectory duration changed to: %.2f seconds",
                  trajectory_duration_);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_node()->get_logger(), "Invalid trajectory duration: %s", e.what());
    }
    return;
  }

  if (command.rfind("mode:", 0) == 0) {
    const std::string mode_str = command.substr(5);
    if (mode_str == "position_impedance") impedance_mode_ = POSITION_IMPEDANCE;
    else if (mode_str == "trajectory_impedance") impedance_mode_ = TRAJECTORY_IMPEDANCE;
    else if (mode_str == "sinusoidal_impedance") impedance_mode_ = SINUSOIDAL_IMPEDANCE;
    else if (mode_str == "compliant_motion") impedance_mode_ = COMPLIANT_MOTION;

    RCLCPP_INFO(get_node()->get_logger(), "Impedance mode changed to: %s", mode_str.c_str());
    return;
  }

  if (command.rfind("compliance:", 0) == 0) {
    try {
      const double new_compliance = std::stod(command.substr(11));
      compliance_factor_ = std::clamp(new_compliance, 0.0, 2.0);
      RCLCPP_INFO(get_node()->get_logger(), "Compliance factor changed to: %.2f", compliance_factor_);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_node()->get_logger(), "Invalid compliance value: %s", e.what());
    }
    return;
  }
}

void ImpedanceController::processExternalCommand() {
  if (external_command_active_) {
    elapsed_time_ = 0.0;
    trajectory_start_q_ = q_;
    RCLCPP_INFO(get_node()->get_logger(), "Processing external command - generating trajectory");
  }
}

Vector7d ImpedanceController::calculateImpedanceTorques() {
  const Vector7d position_error = q_desired_ - q_;
  const Vector7d velocity_error = dq_desired_ - dq_filtered_;

  Vector7d k_local, d_local;
  {
    std::scoped_lock<std::mutex> lock(gains_mutex_);
    k_local = k_gains_;
    d_local = d_gains_;
  }

  return d_local.cwiseProduct(velocity_error) + k_local.cwiseProduct(position_error);
}

void ImpedanceController::applyVelocityFilter(double alpha) {
  alpha = std::clamp(alpha, 0.0, 1.0);
  dq_filtered_ = (1 - alpha) * dq_filtered_ + alpha * dq_;
}

bool ImpedanceController::validateJointLimits(const Vector7d& q) const {
  for (int i = 0; i < num_joints; ++i) {
    if (q(i) < joint_limits_lower[i] || q(i) > joint_limits_upper[i]) return false;
  }
  return true;
}

}  // namespace iitgn_controllers

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(iitgn_controllers::ImpedanceController,
                       controller_interface::ControllerInterface)
