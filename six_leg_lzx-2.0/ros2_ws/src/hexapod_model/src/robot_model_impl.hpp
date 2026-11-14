#pragma once

#include "hexapod_model/robot_model.hpp"

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

namespace hexapod_model {

struct RobotModel::Impl {
  explicit Impl(const std::string & urdf_xml);

  void set_state(const RobotState & state);
  std::size_t set_leg(Leg leg, const Eigen::Vector3d & angles);
  Eigen::Vector3d foot_position(std::size_t leg);
  Eigen::Matrix3d foot_jacobian(std::size_t leg);

  pinocchio::Model model;
  pinocchio::Data data;
  Eigen::VectorXd q;
  Eigen::VectorXd v;
  Eigen::VectorXd zero_acceleration;
  pinocchio::Data::Matrix6x frame_jacobian;
  std::array<int, kJointCount> position_indices{};
  std::array<int, kVelocityCount> velocity_indices{};
  std::array<pinocchio::FrameIndex, kLegCount> foot_frames{};
  JointVector lower_limits;
  JointVector upper_limits;
};

}  // namespace hexapod_model
