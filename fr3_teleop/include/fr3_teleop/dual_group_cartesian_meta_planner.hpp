#ifndef TELEOP_CORE__TELEOP_PLANNERS__DUAL_GROUP_CARTESIAN_META_PLANNER_HPP_
#define TELEOP_CORE__TELEOP_PLANNERS__DUAL_GROUP_CARTESIAN_META_PLANNER_HPP_

#include "teleop_core/teleop_planners/teleop_planner.hpp"
#include <optional>
#include <Eigen/Geometry>
#include <map>
#include <string>

using namespace teleop_core;
namespace fr3_teleop {

class DualGroupCartesianMetaPlanner : public teleop_core::TeleopPlanner {
public:
    void configure(const TeleopPlannerConfig& config) override;
    void init() override;
    void update(const TeleopData& data, std::map<std::string, void*>& planned_states, double dt, int sequence_number) override;

private:
    void updateArmState(const std::optional<Eigen::Isometry3d>& wrist_pose, Eigen::Isometry3d& cartesian_state, double dt, std::string group_name);

    TeleopPlannerConfig config_;
};

} // namespace fr3_teleop

#endif // TELEOP_CORE__TELEOP_PLANNERS__DUAL_GROUP_CARTESIAN_META_PLANNER_HPP_
