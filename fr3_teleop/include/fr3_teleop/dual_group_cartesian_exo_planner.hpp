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
    void updateArmState(const std::optional<Eigen::Isometry3d>& wrist_pose, Eigen::Isometry3d& cartesian_state, double dt, std::string group_name);
};

} // namespace fr3_teleop

#endif // DUAL_GROUP_CARTESIAN_EXO_PLANNER_HPP
