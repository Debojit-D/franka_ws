// hybrid_force_motion_controller_v3.hpp — ADD to private members, near franka_robot_model_
#include <franka_semantic_components/franka_robot_state.hpp>
...
std::unique_ptr<franka_semantic_components::FrankaRobotState> franka_robot_state_;

#include <franka_semantic_components/franka_robot_state.hpp>

std::unique_ptr<franka_semantic_components::FrankaRobotState> franka_robot_state_;

// ADD private method declaration, near updateContactPhase():
void updateExternalWrench();   // NEW: synchronous O_F_ext_hat_K read + filter, replaces wrenchCallback()

// ADD include, near the other franka headers:
#include <franka/robot_state.h> 