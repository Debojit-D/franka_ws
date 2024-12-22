#ifndef DUAL_GROUP_CARTESIAN_EXO_PLANNER_HPP
#define DUAL_GROUP_CARTESIAN_EXO_PLANNER_HPP

#include "teleop_core/teleop_planners/teleop_planner.hpp"
#include <Eigen/Geometry>
#include <optional>

using namespace teleop_core;
namespace fr3_teleop {

class DualGroupCartesianExoPlanner : public teleop_core::TeleopPlanner {
public:

    void configure(const TeleopPlannerConfig& config) override;
    void init() override;
    void update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) override;

private:
    double control_scale_;
    Eigen::Vector3d workspace_offset_;
    Eigen::Vector3d robot_center_;
    double robot_radius_;
    Eigen::Vector3d human_min_;      // Human workspace minimum
    Eigen::Vector3d human_max_;      // Human workspace maximum
    Eigen::Vector3d human_center_;   // Human workspace center
    double human_radius_;

    void updateArmState(const std::optional<Eigen::Isometry3d>& wrist_pose, Eigen::Isometry3d& cartesian_state, double dt, std::string group_name);
};

} // namespace fr3_teleop

#endif // DUAL_GROUP_CARTESIAN_EXO_PLANNER_HPP
