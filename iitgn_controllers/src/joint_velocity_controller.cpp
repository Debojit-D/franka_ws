// IITGN JointVelocityController (FIXED for Franka reflex: accel discontinuity)
//
// Key fixes vs your version:
//  1) Add JERK limiting (continuous acceleration) -> prevents libfranka reflex
//  2) Remove output deadband-to-zero (no hard steps on v_new)
//  3) Do NOT fake dt when dt<=0 (just return OK)
//  4) Keep your EMA + watchdog, but the RT output is always jerk/accel limited
//
//   REQUIRED HEADER CHANGE (joint_velocity_controller.hpp):
//   Add this member to the class (private):
//     std::array<double, num_joints> last_acc_{{0,0,0,0,0,0,0}};
//
// (Everything else can remain the same.)

#include "iitgn_controllers/joint_velocity_controller.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>

namespace iitgn_controllers
{

// -----------------------
// Tunables (constants)
// -----------------------
static constexpr double EPS_VEL = 1e-3;           // [rad/s] input deadband (OK)
static constexpr double V_MAX   = 2.0;            // [rad/s] clamp
static constexpr double A_MAX   = 4.0;            // [rad/s^2] accel limit
static constexpr double J_MAX   = 150.0;          // [rad/s^3] jerk limit (start 50-200)

static constexpr double COMMAND_TIMEOUT_S = 0.5;  // [s] watchdog timeout
static constexpr double DECAY_FACTOR      = 0.95; // decay per update tick (target-side)

static constexpr double SMOOTH_ALPHA      = 0.10; // EMA on incoming commands (callback-side)

// ============================================================================
// Interface configs
// ============================================================================
controller_interface::InterfaceConfiguration
JointVelocityController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (size_t i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  }
  return config;
}

controller_interface::InterfaceConfiguration
JointVelocityController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (size_t i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  }
  return config;
}

// ============================================================================
// on_init()
// ============================================================================
CallbackReturn JointVelocityController::on_init()
{
  try {
    auto_declare<std::string>("arm_id", arm_id_);
    auto_declare<bool>("gazebo", gazebo_);

    desired_velocities_rt_.fill(0.0);
    smoothed_velocities_cb_.fill(0.0);
    rt_cmd_.writeFromNonRT(desired_velocities_rt_);

    new_cmd_.store(false, std::memory_order_relaxed);
    time_since_cmd_ = 0.0;

    saw_first_command_ = false;

    last_sent_.fill(0.0);
    last_acc_.fill(0.0);   // <-- requires header member

  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_init: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

// ============================================================================
// on_configure()
// ============================================================================
CallbackReturn
JointVelocityController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  try {
    auto node = get_node();

    arm_id_ = node->get_parameter("arm_id").as_string();
    gazebo_ = node->get_parameter("gazebo").as_bool();

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
                 .best_effort()
                 .durability_volatile();

    commands_sub_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
      "~/commands",
      qos,
      std::bind(&JointVelocityController::velocity_command_callback, this, std::placeholders::_1));

    const std::string node_ns   = node->get_namespace();
    const std::string node_name = node->get_name();

    std::string fq_name;
    if (node_ns.empty() || node_ns == "/") {
      fq_name = node_name;
    } else {
      fq_name = node_ns + "/" + node_name;
    }

    RCLCPP_INFO(
      node->get_logger(),
      "JointVelocityController on_configure: arm_id='%s', gazebo=%s, subscribed to '%s/commands', num_joints=%zu",
      arm_id_.c_str(),
      gazebo_ ? "true" : "false",
      fq_name.c_str(),
      num_joints);

  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_configure: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

// ============================================================================
// on_activate()
// ============================================================================
CallbackReturn
JointVelocityController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto node = get_node();

  desired_velocities_rt_.fill(0.0);
  smoothed_velocities_cb_.fill(0.0);
  rt_cmd_.writeFromNonRT(desired_velocities_rt_);

  new_cmd_.store(false, std::memory_order_relaxed);
  time_since_cmd_ = 0.0;
  saw_first_command_ = false;

  // --- Sanity checks ---
  if (command_interfaces_.size() < num_joints || state_interfaces_.size() < num_joints) {
    RCLCPP_ERROR(
      node->get_logger(),
      "Activate failed: command_if=%zu state_if=%zu (need %zu). Check arm_id / interface names.",
      command_interfaces_.size(), state_interfaces_.size(), num_joints);
    return CallbackReturn::ERROR;
  }

  // --- Initialize from current measured joint velocities to avoid a step at takeover ---
  for (size_t i = 0; i < num_joints; ++i) {
    const double v_meas = state_interfaces_[i].get_value();
    last_sent_[i] = v_meas;
    last_acc_[i]  = 0.0;
    command_interfaces_[i].set_value(v_meas);  // start exactly at current
  }

  RCLCPP_INFO(
    node->get_logger(),
    "JointVelocityController activated: initialized from measured joint velocities.");

  return CallbackReturn::SUCCESS;
}

// ============================================================================
// on_deactivate()
// ============================================================================
CallbackReturn
JointVelocityController::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  desired_velocities_rt_.fill(0.0);
  smoothed_velocities_cb_.fill(0.0);
  rt_cmd_.writeFromNonRT(desired_velocities_rt_);

  new_cmd_.store(false, std::memory_order_relaxed);
  time_since_cmd_ = 0.0;

  last_sent_.fill(0.0);
  last_acc_.fill(0.0);   // <-- requires header member

  const size_t n_cmd = std::min(command_interfaces_.size(), desired_velocities_rt_.size());
  for (size_t i = 0; i < n_cmd; ++i) {
    command_interfaces_[i].set_value(0.0);
  }

  RCLCPP_INFO(get_node()->get_logger(), "JointVelocityController deactivated: all commands set to 0.0");
  return CallbackReturn::SUCCESS;
}

// ============================================================================
// velocity_command_callback()  (ROS thread)
// ============================================================================
void JointVelocityController::velocity_command_callback(
  const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
  std::array<double, num_joints> cmd_out{};
  cmd_out.fill(0.0);

  // Empty message = explicit stop (still a new command event)
  if (!msg || msg->data.empty()) {
    smoothed_velocities_cb_.fill(0.0);
    rt_cmd_.writeFromNonRT(smoothed_velocities_cb_);
    new_cmd_.store(true, std::memory_order_release);
    return;
  }

  const size_t n = std::min(msg->data.size(), cmd_out.size());

  for (size_t i = 0; i < n; ++i) {
    const double raw = msg->data[i];

    // EMA on input (non-RT)
    double v = SMOOTH_ALPHA * raw + (1.0 - SMOOTH_ALPHA) * smoothed_velocities_cb_[i];

    // Input deadband is fine (target-side)
    if (std::abs(v) < EPS_VEL) {
      v = 0.0;
    }

    smoothed_velocities_cb_[i] = v;
    cmd_out[i] = v;
  }

  for (size_t i = n; i < cmd_out.size(); ++i) {
    smoothed_velocities_cb_[i] = 0.0;
    cmd_out[i] = 0.0;
  }

  rt_cmd_.writeFromNonRT(cmd_out);
  new_cmd_.store(true, std::memory_order_release);

  if (!saw_first_command_) {
    saw_first_command_ = true;
    RCLCPP_INFO(
      get_node()->get_logger(),
      "JointVelocityController received first velocity command (%zu elements).",
      msg->data.size());
  }
}

// ============================================================================
// update()  (controller manager loop)
//  - Pull latest command OR watchdog-decay target
//  - Clamp target velocity
//  - Jerk-limit (=> continuous acceleration) + accel-limit
// ============================================================================
controller_interface::return_type
JointVelocityController::update(const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  const double dt = period.seconds();
  if (dt <= 0.0) {
    const size_t n_cmd =
        std::min(command_interfaces_.size(), desired_velocities_rt_.size());
    for (size_t i = 0; i < n_cmd; ++i) {
      command_interfaces_[i].set_value(last_sent_[i]);  // hold last command
    }
    return controller_interface::return_type::OK;
  }


  // 1) Pull latest command OR watchdog-decay (target-side)
  const bool got_new = new_cmd_.exchange(false, std::memory_order_acq_rel);

  if (got_new) {
    if (const auto* cmd = rt_cmd_.readFromRT()) {
      desired_velocities_rt_ = *cmd;
    }
    time_since_cmd_ = 0.0;
  } else {
    time_since_cmd_ += dt;

    if (time_since_cmd_ > COMMAND_TIMEOUT_S) {
      // Decay the *target*; the actual output is still jerk/accel limited.
      for (auto& v : desired_velocities_rt_) {
        v *= DECAY_FACTOR;
        // Keep this as target-side cleanup only
        if (std::abs(v) < EPS_VEL) {
          v = 0.0;
        }
      }
    }
  }

  // 2) Clamp + jerk/accel limit + write
  const size_t n_cmd = std::min(command_interfaces_.size(), desired_velocities_rt_.size());

  for (size_t i = 0; i < n_cmd; ++i) {
    // Target velocity (clamped)
    const double v_target = std::clamp(desired_velocities_rt_[i], -V_MAX, V_MAX);

    // Previous command we sent last cycle
    const double v_prev = last_sent_[i];

    // Desired acceleration to reach target in one step
    double a_des = (v_target - v_prev) / dt;

    // Accel clamp
    a_des = std::clamp(a_des, -A_MAX, A_MAX);

    // Jerk clamp: limit change in acceleration
    double da = a_des - last_acc_[i];
    const double da_max = J_MAX * dt;
    da = std::clamp(da, -da_max, da_max);

    const double a_new = last_acc_[i] + da;

    // Integrate
    const double v_new = v_prev + a_new * dt;

    // IMPORTANT: no hard output deadband-to-zero here (avoids steps)
    command_interfaces_[i].set_value(v_new);

    last_sent_[i] = v_new;
    last_acc_[i]  = a_new;
  }

  return controller_interface::return_type::OK;
}

}  // namespace iitgn_controllers

PLUGINLIB_EXPORT_CLASS(
  iitgn_controllers::JointVelocityController,
  controller_interface::ControllerInterface)
