#include "robot_model_impl.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hexapod_model {

Eigen::Vector3d RobotModel::Impl::foot_position(std::size_t leg)
{
  pinocchio::framesForwardKinematics(model, data, q);
  return data.oMf[foot_frames[leg]].translation();
}

Eigen::Matrix3d RobotModel::Impl::foot_jacobian(std::size_t leg)
{
  pinocchio::computeJointJacobians(model, data, q);
  pinocchio::updateFramePlacements(model, data);
  frame_jacobian.setZero();
  pinocchio::getFrameJacobian(
    model, data, foot_frames[leg], pinocchio::LOCAL_WORLD_ALIGNED, frame_jacobian);
  Eigen::Matrix3d result;
  for (int joint = 0; joint < 3; ++joint) {
    result.col(joint) = frame_jacobian.topRows<3>().col(
      velocity_indices[6 + leg * 3 + joint]);
  }
  return result;
}

Eigen::Vector3d RobotModel::forward_kinematics(Leg leg, const Eigen::Vector3d & angles)
{
  const auto index = impl_->set_leg(leg, angles);
  return impl_->foot_position(index);
}

Eigen::Matrix3d RobotModel::leg_jacobian(Leg leg, const Eigen::Vector3d & angles)
{
  const auto index = impl_->set_leg(leg, angles);
  return impl_->foot_jacobian(index);
}

IkResult RobotModel::inverse_kinematics(
  Leg leg, const Eigen::Vector3d & target, const Eigen::Vector3d & seed,
  const IkOptions & options)
{
  const auto index = impl_->set_leg(leg, seed);
  if (!target.allFinite() || options.max_iterations <= 0 ||
    !std::isfinite(options.position_tolerance) || options.position_tolerance <= 0.0 ||
    !std::isfinite(options.damping) || options.damping <= 0.0 ||
    !std::isfinite(options.max_joint_step) || options.max_joint_step <= 0.0)
  {
    throw std::invalid_argument("Invalid IK target or solver options");
  }
  const Eigen::Vector3d lower = impl_->lower_limits.segment<3>(index * 3);
  const Eigen::Vector3d upper = impl_->upper_limits.segment<3>(index * 3);
  IkResult result;
  result.joint_positions = seed.cwiseMax(lower).cwiseMin(upper);

  for (int iteration = 0; iteration <= options.max_iterations; ++iteration) {
    impl_->set_leg(leg, result.joint_positions);
    const Eigen::Vector3d error = target - impl_->foot_position(index);
    result.position_error = error.norm();
    result.iterations = iteration;
    if (result.position_error <= options.position_tolerance) {
      result.status = IkStatus::Converged;
      return result;
    }
    if (iteration == options.max_iterations) {
      return result;
    }

    const Eigen::Matrix3d jacobian = impl_->foot_jacobian(index);
    Eigen::Matrix3d normal = jacobian * jacobian.transpose();
    normal.diagonal().array() += options.damping * options.damping;
    Eigen::Vector3d step = jacobian.transpose() * normal.ldlt().solve(error);
    if (!step.allFinite()) {
      result.status = IkStatus::Stalled;
      return result;
    }
    const double largest = step.cwiseAbs().maxCoeff();
    if (largest > options.max_joint_step) {
      step *= options.max_joint_step / largest;
    }

    bool accepted = false;
    double scale = 1.0;
    for (int trial = 0; trial < 12; ++trial) {
      const Eigen::Vector3d candidate =
        (result.joint_positions + scale * step).cwiseMax(lower).cwiseMin(upper);
      impl_->set_leg(leg, candidate);
      const double candidate_error = (target - impl_->foot_position(index)).norm();
      if (candidate_error < result.position_error) {
        result.joint_positions = candidate;
        accepted = true;
        break;
      }
      scale *= 0.5;
    }
    if (!accepted) {
      result.status = IkStatus::Stalled;
      return result;
    }
  }
  return result;
}

Kinematics RobotModel::kinematics(const RobotState & state)
{
  impl_->set_state(state);
  auto & model = impl_->model;
  auto & data = impl_->data;
  pinocchio::computeJointJacobians(model, data, impl_->q);
  pinocchio::forwardKinematics(model, data, impl_->q, impl_->v, impl_->zero_acceleration);
  pinocchio::updateFramePlacements(model, data);

  Kinematics result;
  for (int leg = 0; leg < kLegCount; ++leg) {
    const auto frame = impl_->foot_frames[leg];
    result.foot_positions[leg] = data.oMf[frame].translation();
    result.foot_velocities[leg] =
      pinocchio::getFrameVelocity(model, data, frame, pinocchio::LOCAL_WORLD_ALIGNED).linear();
    result.contact_bias_acceleration.segment<3>(leg * 3) =
      pinocchio::getFrameClassicalAcceleration(
      model, data, frame, pinocchio::LOCAL_WORLD_ALIGNED).linear();
    impl_->frame_jacobian.setZero();
    pinocchio::getFrameJacobian(
      model, data, frame, pinocchio::LOCAL_WORLD_ALIGNED, impl_->frame_jacobian);
    for (int column = 0; column < kVelocityCount; ++column) {
      result.contact_jacobian.block<3, 1>(leg * 3, column) =
        impl_->frame_jacobian.topRows<3>().col(impl_->velocity_indices[column]);
    }
  }
  return result;
}

}  // namespace hexapod_model
