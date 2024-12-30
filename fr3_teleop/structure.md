Teleop configuration file can be updated as follows, where user can specify calibration params (later calibration profiles can be added) and choose the ik implementation with the right safety margins

```yaml
teleop_supervisor_node:
  ros__parameters:
    teleop_interface:
      - rod_name: "exo"
        controllable_frames: 
          - left
          - right
        is_head_controllable: false
        is_torso_controllable: false
        gripper_type: "simple_gripper"

    planners:
      - name: "exo_joint_planner"
        type: "fr3_teleop::DualGroupJointExoPlanner"
        planning_groups: 
          - left_arm
          - right_arm

    inverse_kinematics_types:
      - kdl_impl:
        type: "position" # "velocity" can be added later
        name: "kdl::IKSolver" # name of the solver
        safety_margin: 0.3 # radians
        joint_limits: # make sure the number of joint names in the
                      # planning group matches the number of joint here
            max:
              - 2.7437
              - 1.7837
              - 2.9007
              - -0.1518
              - 2.8065
              - 4.5169
              - 3.0159 
            min:
            - -2.7437
            - -1.7837
            - -2.9007
            - -3.0421
            - -2.8065
            - 0.5445
            - -3.0159


    planning_groups:
      - group_name: "left_arm"
        group_type: "joint"
        group_joint_names: 
          - fr3_left_joint1
          - fr3_left_joint2
          - fr3_left_joint3
          - fr3_left_joint4
          - fr3_left_joint5
          - fr3_left_joint6
          - fr3_left_joint7
        calibration_transformation:
          # operations performed in order
          scale: 0.8
          translation:
            x: 0.0
            y: 0.0
            z: -0.8
          rotation: # here the gripper rotation can be taken care of
            x: 0.0
            y: 0.0
            z: 0.0
            w: 1.0
        inverse_kinematics_type: "kdl_impl"

      - group_name: "right_arm"
        group_type: "joint"
        group_joint_names: 
          - fr3_right_joint1
          - fr3_right_joint2
          - fr3_right_joint3
          - fr3_right_joint4
          - fr3_right_joint5
          - fr3_right_joint6
          - fr3_right_joint7
        calibration_transformation:
          scale: 0.8
          translation:
            x: 0.0
            y: 0.0
            z: -0.8
          rotation:
            x: 0.0
            y: 0.0
            z: 0.0
            w: 1.0
        inverse_kinematics_type: "kdl_impl"
```

The teleop planner class with additional structures- calibration profile, inverse kinematics config
```cpp

struct CalibrationConfig {
    double scaling_factor;
    std::vector<double> translation;
    std::vector<double> rotation;
};

struct InverseKinematicsConfig {
    std::string name;
    std::string type;
    double safety_margin;
    std::vector<std::pair<double, double>> joint_limits; // min, max
};

class TeleopPlanner {
public:
    virtual ~TeleopPlanner() = default;

    // Configure the planner with system-specific configuration
    virtual void configure(
      const TeleopPlannerConfig& planner_config, 
      const std::unordered_map<std::string, CalibrationConfig>& calibration_config,
      const std::unordered_map<std::string, InverseKinematics>& ik_config) {
        planner_config_ = planner_config;
        calibration_config_ = calibration_config;
        ik_config_ = ik_config;
    }

    // Initialize the planner with initial conditions (this can include state reset, etc.)
    virtual void init() = 0;

    // Update the planner with the current teleoperation data, planned state, delta time, and sequence number
    virtual void update(const teleop_core::TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) = 0;

protected:
    TeleopPlannerConfig planner_config_;
    std::unordered_map<std::string, CalibrationConfig> calibration_config_; // maps the planning group to its corresponding calibration config 
    std::unordered_map<std::string, InverseKinematicsConfig> ik_config_; // similar for inverse kinematics
    InverseKinematicsBaseSolver ik_solver_;
};
```
After this the specific implementation of populating the configs can be added as well

Just like the teleop planners inverse kinematics can be added as such in the directory structure and can be configurable in the yaml
```
teleop_core/
. (other files and directories)
.
├── include
│   └── teleop_core
│       ├── inverse_kinematics
│       │   ├── ik_base.hpp
.
.
fr3_teleop/
. (other files and directories)
.
└── src
        ├── inverse_kinematics
        │   ├── kdl_impl.cpp (KDL implementation of ik by inheriting the base ik class)
.
.

```