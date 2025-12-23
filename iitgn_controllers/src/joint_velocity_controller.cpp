// IITGN JointVelocityController (FIXED - no clock in update)
//
// Subscribes to:   ~/commands   (std_msgs/msg/Float64MultiArray)
// Writes to:       command_interfaces_[i]  (joint velocity)
//
// Safety + smoothness:
//  - Input smoothing (exp moving average) done in ROS callback thread
//  - RT-safe handoff of latest command to update() via RealtimeBuffer
//  - Watchdog timeout: if commands stop -> exponential decay to zero
//  - Deadband: kill tiny velocities to avoid micro-jitter
//  - Clamp velocities and limit acceleration
//
// Change implemented here (ONLY):
//  ✅ Remove steady_clock calls from update()
//  ✅ Replace "timestamp age" with:
//      - atomic new_cmd_ flag (set in callback)
//      - time_since_cmd_ accumulator (advanced by period.dt in update)
//
// Old behavior: “if last message older than timeout → decay”
// New behavior: “if no new message for longer than timeout → decay”
// Same semantics, cheaper RT.
//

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
static constexpr double EPS_VEL = 1e-3;          // [rad/s] deadband threshold
static constexpr double V_MAX   = 2.0;           // [rad/s] clamp
static constexpr double A_MAX   = 4.0;           // [rad/s^2] accel limit

static constexpr double COMMAND_TIMEOUT_S = 0.5; // [s] watchdog timeout
static constexpr double DECAY_FACTOR      = 0.95;// watchdog decay per update tick

static constexpr double SMOOTH_ALPHA      = 0.10;// smoothing of incoming commands (EMA)

// ============================================================================
// Interface configs
// ============================================================================
controller_interface::InterfaceConfiguration
JointVelocityController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // Expect joint velocity interfaces: <arm_id_>_joint1/velocity, ...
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

  // Read joint position + velocity from hardware
  for (size_t i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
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

    // NEW: flag + accumulator (no clocks in update)
    new_cmd_.store(false, std::memory_order_relaxed);
    time_since_cmd_ = 0.0;

    watchdog_active_   = false;
    saw_first_command_ = false;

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

    // Log where we subscribed (ok here; NOT in update)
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

  // NEW: reset flag + accumulator
  new_cmd_.store(false, std::memory_order_relaxed);
  time_since_cmd_ = 0.0;

  watchdog_active_   = false;
  saw_first_command_ = false;

  const size_t n_cmd = std::min(command_interfaces_.size(), desired_velocities_rt_.size());

  RCLCPP_INFO(
    node->get_logger(),
    "JointVelocityController activated with %zu command interfaces (num_joints=%zu)",
    command_interfaces_.size(),
    num_joints);

  for (size_t i = 0; i < n_cmd; ++i) {
    command_interfaces_[i].set_value(0.0);
  }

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

  // NEW: reset flag + accumulator
  new_cmd_.store(false, std::memory_order_relaxed);
  time_since_cmd_ = 0.0;

  const size_t n_cmd = std::min(command_interfaces_.size(), desired_velocities_rt_.size());
  for (size_t i = 0; i < n_cmd; ++i) {
    command_interfaces_[i].set_value(0.0);
  }

  RCLCPP_INFO(get_node()->get_logger(), "JointVelocityController deactivated: all commands set to 0.0");
  return CallbackReturn::SUCCESS;
}

// ============================================================================
// velocity_command_callback()  (ROS thread)
//  - Applies smoothing (EMA)
//  - Applies deadband
//  - Writes latest command into RT buffer
//  - NEW: sets atomic new_cmd_ flag (no timestamps)
// ============================================================================
void JointVelocityController::velocity_command_callback(
  const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
  auto node = get_node();

  std::array<double, num_joints> cmd_out{};
  cmd_out.fill(0.0);

  // Empty message = explicit stop
  if (!msg || msg->data.empty()) {
    smoothed_velocities_cb_.fill(0.0);
    rt_cmd_.writeFromNonRT(smoothed_velocities_cb_);

    // NEW: mark that a command event happened
    new_cmd_.store(true, std::memory_order_release);

    if (!saw_first_command_) {
      RCLCPP_INFO(
        node->get_logger(),
        "JointVelocityController received empty/stop command before any non-zero command.");
    }
    return;
  }

  const size_t n = std::min(msg->data.size(), cmd_out.size());

  // Exponential smoothing on callback side
  for (size_t i = 0; i < n; ++i) {
    const double raw = msg->data[i];

    double v = SMOOTH_ALPHA * raw + (1.0 - SMOOTH_ALPHA) * smoothed_velocities_cb_[i];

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

  // NEW: mark that a command event happened
  new_cmd_.store(true, std::memory_order_release);

  if (!saw_first_command_) {
    saw_first_command_ = true;
    RCLCPP_INFO(
      node->get_logger(),
      "JointVelocityController received first velocity command (%zu elements).",
      msg->data.size());
  }
}

// ============================================================================
// update()  (controller manager loop)
//  - Reads latest command from RT buffer
//  - Watchdog: if no new commands for longer than timeout -> decay velocities
//  - Clamp + accel limit
//  - Writes to command interfaces
//
// ✅ No clock calls / no logging here.
// ============================================================================
controller_interface::return_type
JointVelocityController::update(const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  double dt = period.seconds();
  if (dt <= 0.0) {
    dt = 0.001;
  }

  // ----------------------------
  // 1) Pull latest command OR watchdog-decay
  // ----------------------------
  const bool got_new = new_cmd_.exchange(false, std::memory_order_acq_rel);

  if (got_new) {
    if (const auto* cmd = rt_cmd_.readFromRT()) {
      desired_velocities_rt_ = *cmd;
    }
    time_since_cmd_ = 0.0;
    watchdog_active_ = false;
  } else {
    time_since_cmd_ += dt;

    if (time_since_cmd_ > COMMAND_TIMEOUT_S) {
      for (auto& v : desired_velocities_rt_) {
        v *= DECAY_FACTOR;
        if (std::abs(v) < EPS_VEL) {
          v = 0.0;
        }
      }
      watchdog_active_ = true;
    }
  }

  // ----------------------------
  // 2) Clamp + accel limit + write
  // ----------------------------
  const size_t n_cmd = std::min(command_interfaces_.size(), desired_velocities_rt_.size());

  for (size_t i = 0; i < n_cmd; ++i) {
    double v_target = std::clamp(desired_velocities_rt_[i], -V_MAX, V_MAX);

    if (std::abs(v_target) < EPS_VEL) {
      v_target = 0.0;
    }

    const double v_prev = command_interfaces_[i].get_value();

    const double dv_max = A_MAX * dt;
    double dv = v_target - v_prev;
    dv = std::clamp(dv, -dv_max, dv_max);

    double v_new = v_prev + dv;

    if (std::abs(v_new) < EPS_VEL) {
      v_new = 0.0;
    }

    command_interfaces_[i].set_value(v_new);
  }

  return controller_interface::return_type::OK;
}

}  // namespace iitgn_controllers

PLUGINLIB_EXPORT_CLASS(
  iitgn_controllers::JointVelocityController,
  controller_interface::ControllerInterface)
