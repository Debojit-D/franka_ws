#include <franka_iisc/joint_position_controller.h>

#include <controller_interface/controller_base.h>
#include <hardware_interface/hardware_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <pluginlib/class_list_macros.h>
#include <ros/ros.h>

namespace franka_iisc {

bool JointPositionController::init(hardware_interface::PositionJointInterface* hw,
                                   ros::NodeHandle& nh) {
  // 1. Get joint names from parameter server
  std::vector<std::string> joint_names;
  if (!nh.getParam("joint_names", joint_names)) {
    ROS_ERROR("JointPositionController: Could not parse joint names.");
    return false;
  }
  if (joint_names.size() != 7) {
    ROS_ERROR_STREAM("JointPositionController: Wrong number of joint names, got "
                     << joint_names.size() << " instead of 7.");
    return false;
  }

  // 2. Retrieve joint handles
  try {
    for (size_t i = 0; i < 7; ++i) {
      position_joint_handles_.push_back(hw->getHandle(joint_names[i]));
    }
  } catch (const hardware_interface::HardwareInterfaceException& e) {
    ROS_ERROR_STREAM("JointPositionController: Exception getting joint handles: " << e.what());
    return false;
  }

  // 3. OPTIONAL: remove or comment out any forced "start position" check
  //    (Your original code checked for a specific start pose and refused to run if not matched)
  //
  //    If you want to allow the robot to start from any position, simply do not check the initial
  //    pose or throw an error.

  // 4. Initialize desired_positions_ from the current robot state (so no big jump on start)
  for (size_t i = 0; i < 7; ++i) {
    desired_positions_[i] = position_joint_handles_[i].getPosition();
  }

  // 5. Subscribe to the /joint_position_controller/command topic
  command_subscriber_ = nh.subscribe<std_msgs::Float64MultiArray>(
      "/joint_position_controller/command", 1,
      &JointPositionController::commandCallback, this);

  return true;
}

void JointPositionController::starting(const ros::Time& /* time */) {
  // This is called once when the controller is started; 
  // we can further initialize or reset timers if needed.
  // For safety, you could again store the current positions here if desired:
  // for (size_t i = 0; i < 7; ++i) {
  //   desired_positions_[i] = position_joint_handles_[i].getPosition();
  // }
}

void JointPositionController::update(const ros::Time& /*time*/,
                                     const ros::Duration& /*period*/) {
  // Continuously command the currently desired positions
  for (size_t i = 0; i < 7; ++i) {
    position_joint_handles_[i].setCommand(desired_positions_[i]);
  }
}

// Callback: update our desired positions from the ROS topic
void JointPositionController::commandCallback(const std_msgs::Float64MultiArrayConstPtr& msg) {
  if (msg->data.size() != 7) {
    ROS_ERROR_STREAM("Received /joint_position_controller/command message with "
                     << msg->data.size() << " elements, but 7 are required!");
    return;
  }
  for (size_t i = 0; i < 7; ++i) {
    desired_positions_[i] = msg->data[i];
  }
}

}  // namespace franka_iisc

// Export the plugin
PLUGINLIB_EXPORT_CLASS(franka_iisc::JointPositionController,
                       controller_interface::ControllerBase)
