// IITGN JointVelocityController
//
// - Subscribes to `commands` (std_msgs/msg/Float64MultiArray) just like the
//   standard JointGroupVelocityController
// - Applies exponential smoothing to commanded velocities
// - Clamps velocities AND limits acceleration
// - Watchdog timeout: if commands stop arriving -> smooth braking to zero
// - Deadband: small velocities are zeroed to avoid micro-jitter
// - (OPTIONAL, real hardware) sets Franka collision behavior via service call
// - Extra logging: watchdog transitions, dt anomalies, first command received

#include "iitgn_controllers/joint_velocity_controller.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/joint_state.hpp>            // still used for state interfaces
#include <std_msgs/msg/float64_multi_array.hpp>       // command message type

#include <franka_msgs/srv/set_full_collision_behavior.hpp>
#include <iitgn_controllers/default_robot_behavior_utils.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <future>
#include <string>
#include <cmath>   // std::abs

namespace iitgn_controllers
{

// Small deadband threshold: anything below this is treated as exactly zero.
static constexpr double EPS_VEL = 1e-3;   // [rad/s]

// Watchdog timestamp (shared for this controller instance).
static std::atomic<int64_t> g_last_cmd_time_ns{0};

controller_interface::InterfaceConfiguration
JointVelocityController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // Expect joint velocity interfaces: fr3_joint1/velocity, ...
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

controller_interface::return_type
JointVelocityController::update(const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  auto node = get_node();
  const auto now = node->now();

  // Control loop dt (seconds)
  double dt_raw = period.seconds();
  double dt = dt_raw;
  if (dt <= 0.0) {
    // This should basically never happen, but if it does, log once and fall back.
    static bool warned_dt_once = false;
    if (!warned_dt_once) {
      RCLCPP_WARN(
        node->get_logger(),
        "JointVelocityController: update period <= 0 (%.9f s). Using fallback dt=0.001.",
        dt_raw);
      warned_dt_once = true;
    }
    dt = 0.001;
  }

  // ----------------------------
  // Safety #1: Watchdog timeout
  // ----------------------------
  constexpr double command_timeout_s = 0.2;   // seconds without cmd -> start braking
  constexpr double decay_factor      = 0.95;  // exponential braking for desired velocities

  const int64_t last_ns = g_last_cmd_time_ns.load(std::memory_order_relaxed);

  // Track transitions for clear logging
  static bool watchdog_active = false;

  if (last_ns != 0) {
    const double dt_cmd = (now.nanoseconds() - last_ns) * 1e-9;
    if (dt_cmd > command_timeout_s) {
      // No recent commands: gently decay desired velocities
      for (auto & v : desired_velocities_) {
        v *= decay_factor;
        // Apply deadband so that decayed near-zero values become exactly zero
        if (std::abs(v) < EPS_VEL) {
          v = 0.0;
        }
      }

      if (!watchdog_active) {
        RCLCPP_WARN(
          node->get_logger(),
          "JointVelocityController watchdog timeout: no commands for %.3f s. "
          "Decaying velocities towards zero.",
          dt_cmd);
        watchdog_active = true;
      }
    } else {
      if (watchdog_active) {
        RCLCPP_INFO(
          node->get_logger(),
          "JointVelocityController watchdog recovered: last command %.3f s ago.",
          dt_cmd);
        watchdog_active = false;
      }
    }
  }
  // else: no command ever received -> keep zeros (on_activate wrote zeros once)

  // ----------------------------
  // Safety #2: Clamp + accel limit + write
  // ----------------------------
  constexpr double vmax = 0.5;   // rad/s (max allowed joint velocity)
  constexpr double amax = 2.0;   // rad/s^2 (max allowed joint acceleration)

  const size_t n_cmd = std::min(command_interfaces_.size(), desired_velocities_.size());

  for (size_t i = 0; i < n_cmd; ++i) {
    // Target velocity after clamping
    double v_target = std::clamp(desired_velocities_[i], -vmax, vmax);

    // Deadband on the target (post-clamp)
    if (std::abs(v_target) < EPS_VEL) {
      v_target = 0.0;
    }

    // Previous command actually sent to hardware
    double v_prev = command_interfaces_[i].get_value();

    // Acceleration limiting: |v_new - v_prev| <= amax * dt
    double dv     = v_target - v_prev;
    double dv_max = amax * dt;
    dv            = std::clamp(dv, -dv_max, dv_max);
    double v_new  = v_prev + dv;

    // Deadband on the final command as well
    if (std::abs(v_new) < EPS_VEL) {
      v_new = 0.0;
    }

    command_interfaces_[i].set_value(v_new);
  }

  return controller_interface::return_type::OK;
}

CallbackReturn JointVelocityController::on_init()
{
  try {
    auto node = get_node();
    // Subscribe to std_msgs/Float64MultiArray on "commands"
    // Full topic becomes: /<ns>/<controller_name>/commands
    commands_sub_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
      "~/commands",
      rclcpp::SystemDefaultsQoS(),
      std::bind(&JointVelocityController::velocity_command_callback, this, std::placeholders::_1));

    desired_velocities_.fill(0.0);
    g_last_cmd_time_ns.store(0, std::memory_order_relaxed);

    // Humble does not have get_fully_qualified_name(), so build it manually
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
      "JointVelocityController on_init: subscribed to '%s/commands', num_joints=%zu",
      fq_name.c_str(), num_joints);

  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_init: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn
JointVelocityController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // OPTIONAL: Set collision behavior (hardware). Best-effort.
  auto node = get_node();
  const std::string srv_name = "service_server/set_full_collision_behavior";

  auto client = node->create_client<franka_msgs::srv::SetFullCollisionBehavior>(srv_name);

  if (client->wait_for_service(std::chrono::milliseconds(500))) {
    auto request = iitgn_controllers::DefaultRobotBehavior::getDefaultCollisionBehaviorRequest();
    auto future  = client->async_send_request(request);

    const auto status = future.wait_for(std::chrono::seconds(2));
    if (status == std::future_status::ready && future.get()) {
      RCLCPP_INFO(node->get_logger(), "Default Franka collision behavior set.");
    } else {
      RCLCPP_WARN(
        node->get_logger(),
        "Collision behavior call timed out/failed (continuing).");
    }
  } else {
    RCLCPP_WARN(
      node->get_logger(),
      "Collision behavior service '%s' not available (skipping).", srv_name.c_str());
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn
JointVelocityController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto node = get_node();

  desired_velocities_.fill(0.0);
  g_last_cmd_time_ns.store(node->now().nanoseconds(), std::memory_order_relaxed);

  const size_t n_cmd = std::min(command_interfaces_.size(), desired_velocities_.size());

  RCLCPP_INFO(
    node->get_logger(),
    "JointVelocityController activated with %zu command interfaces (num_joints = %zu)",
    command_interfaces_.size(), num_joints);

  // Log the interface names once for debugging (helps match YAML <-> hardware)
  for (size_t i = 0; i < n_cmd; ++i) {
    RCLCPP_INFO(
      node->get_logger(),
      "  command_interface[%zu] = '%s'",
      i, command_interfaces_[i].get_name().c_str());
  }

  // Write zeros once immediately (extra safety)
  for (size_t i = 0; i < n_cmd; ++i) {
    command_interfaces_[i].set_value(0.0);
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn
JointVelocityController::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  desired_velocities_.fill(0.0);
  g_last_cmd_time_ns.store(0, std::memory_order_relaxed);

  const size_t n_cmd = std::min(command_interfaces_.size(), desired_velocities_.size());
  for (size_t i = 0; i < n_cmd; ++i) {
    command_interfaces_[i].set_value(0.0);
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "JointVelocityController deactivated: all commands set to 0.0");

  return CallbackReturn::SUCCESS;
}

// Callback taking Float64MultiArray (commands)
void JointVelocityController::velocity_command_callback(
  const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
  constexpr double alpha = 0.1;  // smoothing of incoming commands
  auto node = get_node();

  static bool saw_first_command = false;

  if (!msg || msg->data.empty()) {
    // Empty/invalid message -> treat as "explicit stop" but still update timestamp
    desired_velocities_.fill(0.0);
    g_last_cmd_time_ns.store(node->now().nanoseconds(), std::memory_order_relaxed);

    if (!saw_first_command) {
      RCLCPP_INFO(
        node->get_logger(),
        "JointVelocityController received empty/stop command before any non-zero command.");
    }
    return;
  }

  const size_t n = std::min(msg->data.size(), desired_velocities_.size());
  for (size_t i = 0; i < n; ++i) {
    double raw_cmd = msg->data[i];

    // Exponential smoothing
    double v_smoothed =
      alpha * raw_cmd + (1.0 - alpha) * desired_velocities_[i];

    // Deadband: kill tiny velocities at the source
    if (std::abs(v_smoothed) < EPS_VEL) {
      v_smoothed = 0.0;
    }

    desired_velocities_[i] = v_smoothed;
  }

  // Any remaining joints (if msg shorter than expected) -> zero
  for (size_t i = n; i < desired_velocities_.size(); ++i) {
    desired_velocities_[i] = 0.0;
  }

  // Update watchdog timestamp on every valid callback
  g_last_cmd_time_ns.store(node->now().nanoseconds(), std::memory_order_relaxed);

  if (!saw_first_command) {
    saw_first_command = true;
    RCLCPP_INFO(
      node->get_logger(),
      "JointVelocityController received first velocity command (%zu elements).", msg->data.size());
  }
}

}  // namespace iitgn_controllers

PLUGINLIB_EXPORT_CLASS(
  iitgn_controllers::JointVelocityController,
  controller_interface::ControllerInterface)
