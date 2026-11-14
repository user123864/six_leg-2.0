#pragma once

#include <hexapod_gait/tripod_gait.hpp>
#include <hexapod_model/robot_model.hpp>
#include <hexapod_safety/safety_supervisor.hpp>
#include <string>

namespace hexapod_gait {

// These are the same complete named gain settings used by the offline adapter.
hexapod_safety::CommandSet load_joint_gains(const std::string & path);
FootPositions neutral_feet(hexapod_model::RobotModel &, const hexapod_model::JointVector &);

struct JointControlResult {
  hexapod_safety::CommandSet command;
  bool ik_ok = true;
  double maximum_ik_error = 0.0;
};

// Single-owner shared offline/ROS calculation. It generates references only;
// the calling adapter decides whether an invalid result may be published.
class JointSpaceControl {
public:
  JointSpaceControl(hexapod_model::RobotModel &, const hexapod_model::JointVector & seed,
    const hexapod_safety::CommandSet & gains);
  JointControlResult compute(const hexapod_model::RobotState &, const Sample &,
    const Config &, bool periodic_support);
private:
  hexapod_model::RobotModel & model_;
  hexapod_model::JointVector seed_;
  hexapod_safety::CommandSet gains_;
};
}  // namespace hexapod_gait
