#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <memory>
#include <string>

namespace hexapod_model {

constexpr int kLegCount = 6;
constexpr int kJointCount = 18;
constexpr int kVelocityCount = 24;

enum class Leg : std::size_t { LF, LM, LR, RF, RM, RR };
using JointVector = Eigen::Matrix<double, kJointCount, 1>;
using GeneralizedVector = Eigen::Matrix<double, kVelocityCount, 1>;
using MassMatrix = Eigen::Matrix<double, kVelocityCount, kVelocityCount>;
using ContactJacobian = Eigen::Matrix<double, kJointCount, kVelocityCount>;

const std::array<std::string, kJointCount> & joint_names();
const std::array<std::string, kLegCount> & foot_frame_names();

// SI units and URDF joint coordinates throughout. The quaternion maps base to
// world. Base linear/angular velocities are expressed in the base frame.
struct RobotState {
  Eigen::Vector3d base_position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond base_orientation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d base_linear_velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d base_angular_velocity = Eigen::Vector3d::Zero();
  JointVector joint_positions = JointVector::Zero();
  JointVector joint_velocities = JointVector::Zero();
};

struct Kinematics {
  std::array<Eigen::Vector3d, kLegCount> foot_positions;
  std::array<Eigen::Vector3d, kLegCount> foot_velocities;
  // World-aligned linear Jacobian, stacked LF, LM, LR, RF, RM, RR.
  // Columns are [base linear, base angular, canonical 18 joint velocities].
  ContactJacobian contact_jacobian = ContactJacobian::Zero();
  Eigen::Matrix<double, kJointCount, 1> contact_bias_acceleration =
    Eigen::Matrix<double, kJointCount, 1>::Zero();  // Jdot * v, world frame
};

struct Dynamics {
  // M * a + nonlinear_effects = [0(6); joint_torques] + J.transpose() * forces.
  // a differentiates the base-frame velocity coordinates used by RobotState.
  MassMatrix mass_matrix = MassMatrix::Zero();
  GeneralizedVector nonlinear_effects = GeneralizedVector::Zero();
  GeneralizedVector gravity = GeneralizedVector::Zero();
  Eigen::Vector3d center_of_mass = Eigen::Vector3d::Zero();  // world frame
  double total_mass = 0.0;
};

struct IkOptions {
  int max_iterations = 150;
  double position_tolerance = 1.0e-6;  // metres
  double damping = 1.0e-4;
  double max_joint_step = 0.2;  // radians per iteration
};

enum class IkStatus { Converged, IterationLimit, Stalled };

struct IkResult {
  IkStatus status = IkStatus::IterationLimit;
  Eigen::Vector3d joint_positions = Eigen::Vector3d::Zero();
  double position_error = 0.0;
  int iterations = 0;
  bool converged() const noexcept { return status == IkStatus::Converged; }
};

// One instance per control thread. Scratch storage is reused and calls on one
// instance must not overlap. Construction and iterative IK are outside the
// real-time loop. A 500 Hz execution budget must be measured on the target CPU.
// Input must be expanded URDF XML containing base_link and all six foot links.
class RobotModel {
public:
  explicit RobotModel(const std::string & urdf_xml);
  static RobotModel from_urdf_file(const std::string & path);
  ~RobotModel();
  RobotModel(RobotModel &&) noexcept;
  RobotModel & operator=(RobotModel &&) noexcept;
  RobotModel(const RobotModel &) = delete;
  RobotModel & operator=(const RobotModel &) = delete;

  const JointVector & lower_joint_limits() const noexcept;
  const JointVector & upper_joint_limits() const noexcept;

  // Positions and the 3x3 Jacobian are relative to and expressed in base_link.
  Eigen::Vector3d forward_kinematics(Leg leg, const Eigen::Vector3d & angles);
  Eigen::Matrix3d leg_jacobian(Leg leg, const Eigen::Vector3d & angles);
  // Bounded, seeded local solve. Failure returns the best bounded iterate.
  // A failed local solve does not establish global unreachability.
  IkResult inverse_kinematics(
    Leg leg, const Eigen::Vector3d & target, const Eigen::Vector3d & seed,
    const IkOptions & options = IkOptions{});

  Kinematics kinematics(const RobotState & state);
  Dynamics dynamics(const RobotState & state);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace hexapod_model
