#pragma once

// ============================================================================
// Standard Library
// ============================================================================
#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <functional>

// ============================================================================
// Eigen
// ============================================================================
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

// ============================================================================
// ROS2
// ============================================================================
#include <controller_interface/controller_interface.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>

#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

// ============================================================================
// Franka Semantic Components
// ============================================================================
#include <franka/robot_state.h>

#include <franka_semantic_components/franka_cartesian_pose_interface.hpp>
#include <franka_semantic_components/franka_robot_model.hpp>
#include <franka_semantic_components/franka_robot_state.hpp>

namespace iitgn_controllers
{

using CallbackReturn =
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class HybridForceMotionController
    : public controller_interface::ControllerInterface
{
public:

    static constexpr size_t num_joints = 7;

    using Vector6d   = Eigen::Matrix<double, 6, 1>;
    using Vector7d   = Eigen::Matrix<double, 7, 1>;

    using Matrix6d   = Eigen::Matrix<double, 6, 6>;
    using Matrix7d   = Eigen::Matrix<double, 7, 7>;

    using Jacobian6x7 = Eigen::Matrix<double, 6, 7>;

    HybridForceMotionController() = default;
    ~HybridForceMotionController() override = default;

    // ------------------------------------------------------------------------
    // ros2_control Interface
    // ------------------------------------------------------------------------

    controller_interface::InterfaceConfiguration
    command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration
    state_interface_configuration() const override;

    controller_interface::return_type update(
        const rclcpp::Time& time,
        const rclcpp::Duration& period) override;

    // ------------------------------------------------------------------------
    // Lifecycle
    // ------------------------------------------------------------------------

    CallbackReturn on_init() override;

    CallbackReturn on_configure(
        const rclcpp_lifecycle::State&) override;

    CallbackReturn on_activate(
        const rclcpp_lifecycle::State&) override;

    CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State&) override;

private:

    // ========================================================================
    // ROS Callbacks
    // ========================================================================

    void commandCallback(
        const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    void configCallback(
        const std_msgs::msg::String::SharedPtr msg);

    rcl_interfaces::msg::SetParametersResult
    parametersCallback(
        const std::vector<rclcpp::Parameter>& parameters);

    // ========================================================================
    // Robot State Update
    // ========================================================================

    void updateJointStates();

    void updateExternalWrench();

    void updateKinematicsCache();

    void applyVelocityFilter(double alpha);

    // ========================================================================
    // Hybrid Controller
    // ========================================================================

    Vector7d calculateHybridTorques(double dt);

    Matrix6d computeLambda0(
        const Jacobian6x7& J0,
        const Matrix7d& A) const;

    Matrix6d computeOmega() const;

    Vector6d computeFmStar(
        const Jacobian6x7& J0) const;

    Vector6d computeFsStar(
        const Jacobian6x7& J0) const;

    Vector6d computeFaStar(double dt);

    Vector6d computeFrsStar(
        const Jacobian6x7& J0) const;

    Vector7d computeTauS(
        const Matrix7d& A) const;

    // ========================================================================
    // Helper Functions
    // ========================================================================

    double computeNormalForce() const;

    double computeNormalVelocity() const;

    Vector6d computeOrientationError() const;

    Vector7d saturateTorqueRate(
        const Vector7d& tau_target,
        const Vector7d& tau_prev,
        double delta_tau_max);

    bool fillDiag6(
        const std::vector<double>& vec,
        Matrix6d& mat,
        const std::string& name,
        const rclcpp::Logger& logger);

    bool diagNonNegative(
        const Matrix6d& mat);

    bool allFinite(
        const Vector7d& v);

    bool allFinite6(
        const Vector6d& v);

    // ========================================================================
    // Member variables
    // ========================================================================
 
    // Type Definitions
    // =========================================================================

   

    // =========================================================================
    // Parameters (Loaded during configure())
    // =========================================================================

    std::string arm_id_{"fr3"};

    std::string command_topic_;
    std::string config_topic_;

    Matrix6d k_p_motion_;
    Matrix6d k_v_motion_;
    Matrix6d k_v_force_;

    Matrix6d k_fp_;
    Matrix6d k_fi_;

    double lambda_{5.0};

    double k_delta_tau_max_{1.0};

    double velocity_filter_alpha_{0.1};

    double wrench_filter_alpha_{0.2};

    double k_vq_{0.2};

    Eigen::Vector3d max_force_error_;
    Eigen::Vector3d max_torque_error_;

    Eigen::Vector3d max_force_I_error_;
    Eigen::Vector3d max_torque_I_error_;

    Eigen::Vector3d surface_normal_{0.0,0.0,1.0};

    Eigen::Vector3d workspace_min_;
    Eigen::Vector3d workspace_max_;

    double contact_threshold_{0.5};
    double contact_release_ratio_{0.3};
    double contact_debounce_time_{0.03};
    double release_debounce_time_{0.03};
    double approach_timeout_{5.0};

    double contact_debounce_elapsed_{0.0};
    double release_debounce_elapsed_{0.0};
    double approach_elapsed_{0.0};

    // =========================================================================
    // Runtime Robot State
    // =========================================================================

    Vector7d q_ = Vector7d::Zero();

    Vector7d dq_ = Vector7d::Zero();

    Vector7d dq_filtered_ = Vector7d::Zero();

    Jacobian6x7 J0_ = Jacobian6x7::Zero();

    Vector7d tau_J_d_ = Vector7d::Zero();

    Vector7d tau_last_safe_ = Vector7d::Zero();

    bool initialization_flag_{true};

    // =========================================================================
    // Desired Motion Commands
    // =========================================================================

    Eigen::Vector3d p_d_ = Eigen::Vector3d::Zero();

    Eigen::Vector3d dp_d_ = Eigen::Vector3d::Zero();

    Eigen::Vector3d ddp_d_ = Eigen::Vector3d::Zero();

    Eigen::Quaterniond R_d_ = Eigen::Quaterniond::Identity();

    Eigen::Vector3d omega_d_ = Eigen::Vector3d::Zero();

    Eigen::Vector3d domega_d_ = Eigen::Vector3d::Zero();

    // =========================================================================
    // Force Control
    // =========================================================================

    Vector6d f_d_ = Vector6d::Zero();

    Vector6d wrench_meas_ = Vector6d::Zero();

    Vector6d wrench_filtered_ = Vector6d::Zero();

    Vector6d force_error_integral_ = Vector6d::Zero();

    bool wrench_received_once_{false};

    // =========================================================================
    // Hybrid Selection Matrices
    // =========================================================================

    Matrix6d Omega_ = Matrix6d::Identity();

    Matrix6d Omega_bar_ = Matrix6d::Identity();

    std::array<bool,6> constrained_axes_
    {
        false,
        false,
        true,
        false,
        false,
        false
    };

    // =========================================================================
    // Controller State
    // =========================================================================

    enum class Phase
    {
        FREE_MOTION,
        IN_CONTACT
    };

    Phase phase_{Phase::FREE_MOTION};

    // =========================================================================
    // Robot Limits
    // =========================================================================

    std::array<double,num_joints> max_torques_
    {
        87.0,
        87.0,
        87.0,
        87.0,
        12.0,
        12.0,
        12.0
    };

    // =========================================================================
    // ROS Interfaces
    // =========================================================================

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
        command_subscriber_;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
        config_subscriber_;

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
        parameter_callback_handle_;

    // =========================================================================
    // Franka Semantic Components
    // =========================================================================

    std::unique_ptr<
        franka_semantic_components::FrankaCartesianPoseInterface>
        franka_cartesian_pose_;

    std::unique_ptr<
        franka_semantic_components::FrankaRobotModel>
        franka_robot_model_;

    std::unique_ptr<
        franka_semantic_components::FrankaRobotState>
        franka_robot_state_;

    // =========================================================================
    // Synchronization
    // =========================================================================

    mutable std::mutex params_mutex_;

    mutable std::mutex setpoint_mutex_;

    mutable std::mutex wrench_mutex_;
};

} // namespace iitgn_controllers