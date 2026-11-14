#include "robot_model_impl.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>

namespace hexapod_model {

Dynamics RobotModel::dynamics(const RobotState & state)
{
  impl_->set_state(state);
  const auto & model = impl_->model;
  auto & data = impl_->data;
  pinocchio::crba(model, data, impl_->q);
  data.M.triangularView<Eigen::StrictlyLower>() =
    data.M.transpose().triangularView<Eigen::StrictlyLower>();

  Dynamics result;
  for (int row = 0; row < kVelocityCount; ++row) {
    for (int column = 0; column < kVelocityCount; ++column) {
      result.mass_matrix(row, column) =
        data.M(impl_->velocity_indices[row], impl_->velocity_indices[column]);
    }
  }
  pinocchio::nonLinearEffects(model, data, impl_->q, impl_->v);
  for (int row = 0; row < kVelocityCount; ++row) {
    result.nonlinear_effects[row] = data.nle[impl_->velocity_indices[row]];
  }
  pinocchio::computeGeneralizedGravity(model, data, impl_->q);
  for (int row = 0; row < kVelocityCount; ++row) {
    result.gravity[row] = data.g[impl_->velocity_indices[row]];
  }
  result.center_of_mass = pinocchio::centerOfMass(model, data, impl_->q);
  result.total_mass = data.mass[0];
  return result;
}

}  // namespace hexapod_model
