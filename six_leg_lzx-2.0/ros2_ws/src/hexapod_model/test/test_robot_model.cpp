#include "hexapod_model/robot_model.hpp"

#include <Eigen/Cholesky>

#include <cmath>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>

using namespace hexapod_model;

namespace {

void require(bool condition, const std::string & message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

template<typename Function>
void rejects(Function function)
{
  bool rejected = false;
  try {
    function();
  } catch (const std::exception &) {
    rejected = true;
  }
  require(rejected, "invalid input was accepted");
}

GeneralizedVector velocity(const RobotState & state)
{
  GeneralizedVector result;
  result << state.base_linear_velocity, state.base_angular_velocity, state.joint_velocities;
  return result;
}

RobotState advance(const RobotState & state, double dt)
{
  RobotState next = state;
  next.base_position += state.base_orientation * state.base_linear_velocity * dt;
  const double speed = state.base_angular_velocity.norm();
  if (speed > 0.0) {
    next.base_orientation = state.base_orientation *
      Eigen::Quaterniond(Eigen::AngleAxisd(dt * speed, state.base_angular_velocity / speed));
  }
  next.joint_positions += state.joint_velocities * dt;
  return next;
}

void check_legs(RobotModel & model)
{
  const double delta = 1.0e-7;
  for (int leg = 0; leg < kLegCount; ++leg) {
    for (int pose = 0; pose < 5; ++pose) {
      const auto id = static_cast<Leg>(leg);
      const Eigen::Vector3d angles(0.1 * pose - 0.2, -0.35 + 0.1 * pose, 0.8 + 0.1 * pose);
      const auto jacobian = model.leg_jacobian(id, angles);
      for (int joint = 0; joint < 3; ++joint) {
        Eigen::Vector3d plus = angles;
        Eigen::Vector3d minus = angles;
        plus[joint] += delta;
        minus[joint] -= delta;
        const Eigen::Vector3d numerical =
          (model.forward_kinematics(id, plus) - model.forward_kinematics(id, minus)) / (2 * delta);
        require((numerical - jacobian.col(joint)).norm() < 1.0e-8,
          "leg Jacobian disagrees with finite differences");
      }
      const auto target = model.forward_kinematics(id, angles);
      const auto ik = model.inverse_kinematics(
        id, target, angles + Eigen::Vector3d(0.06, -0.05, 0.04));
      require(ik.converged(), "seeded IK did not converge");
      require((model.forward_kinematics(id, ik.joint_positions) - target).norm() < 1.0e-6,
        "IK target position mismatch");
      require((ik.joint_positions - angles).norm() < 1.0e-3, "IK switched local branch");
    }

    const auto unreachable = model.inverse_kinematics(
      static_cast<Leg>(leg), Eigen::Vector3d(10, 10, 10), Eigen::Vector3d::Zero());
    require(!unreachable.converged(), "unreachable target was accepted");
    require(unreachable.joint_positions.allFinite(), "failed IK produced non-finite angles");
    require((unreachable.joint_positions.array() >=
      model.lower_joint_limits().segment<3>(leg * 3).array()).all(), "IK violated lower limits");
    require((unreachable.joint_positions.array() <=
      model.upper_joint_limits().segment<3>(leg * 3).array()).all(), "IK violated upper limits");
    const double residual = (model.forward_kinematics(
        static_cast<Leg>(leg), unreachable.joint_positions) - Eigen::Vector3d(10, 10, 10)).norm();
    require(std::abs(residual - unreachable.position_error) < 1.0e-10,
      "failed IK returned inconsistent residual");
  }
}

void check_floating_base(RobotModel & model)
{
  RobotState state;
  state.base_position << 0.2, -0.1, 0.35;
  state.base_orientation = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY());
  state.base_linear_velocity << 0.2, -0.1, 0.05;
  state.base_angular_velocity << -0.3, 0.2, 0.4;
  for (int joint = 0; joint < kJointCount; ++joint) {
    state.joint_positions[joint] = 0.3 * std::sin(joint + 0.4);
    state.joint_velocities[joint] = 0.2 * std::cos(joint + 0.3);
  }
  const auto kinematics = model.kinematics(state);
  const auto v = velocity(state);
  const double dt = 1.0e-6;
  const auto plus = model.kinematics(advance(state, dt));
  const auto minus = model.kinematics(advance(state, -dt));
  for (int leg = 0; leg < kLegCount; ++leg) {
    const Eigen::Vector3d base_foot = model.forward_kinematics(
      static_cast<Leg>(leg), state.joint_positions.segment<3>(leg * 3));
    const Eigen::Vector3d world_foot = state.base_position + state.base_orientation * base_foot;
    require((world_foot - kinematics.foot_positions[leg]).norm() < 1.0e-12,
      "base/world foot transform mismatch");
    require((kinematics.contact_jacobian.middleRows<3>(leg * 3) * v -
      kinematics.foot_velocities[leg]).norm() < 1.0e-12, "J * v mismatch");
    require(((plus.foot_positions[leg] - minus.foot_positions[leg]) / (2 * dt) -
      kinematics.foot_velocities[leg]).norm() < 1.0e-8, "foot velocity mismatch");
  }
  const Eigen::Matrix<double, kJointCount, 1> numerical_bias =
    (plus.contact_jacobian - minus.contact_jacobian) * v / (2 * dt);
  require((numerical_bias - kinematics.contact_bias_acceleration).norm() < 1.0e-8,
    "contact Jdot * v mismatch");

  const auto dynamics = model.dynamics(state);
  require(dynamics.mass_matrix.allFinite() && dynamics.nonlinear_effects.allFinite(),
    "non-finite dynamics");
  require((dynamics.mass_matrix - dynamics.mass_matrix.transpose()).norm() < 1.0e-12,
    "mass matrix is asymmetric");
  require(Eigen::LLT<MassMatrix>(dynamics.mass_matrix).info() == Eigen::Success,
    "mass matrix is not positive definite");
  require((dynamics.mass_matrix.topLeftCorner<3, 3>() -
    dynamics.total_mass * Eigen::Matrix3d::Identity()).norm() < 1.0e-10,
    "floating-base translational mass mismatch");

  state.base_linear_velocity.setZero();
  state.base_angular_velocity.setZero();
  state.joint_velocities.setZero();
  const auto stationary = model.dynamics(state);
  require((stationary.nonlinear_effects - stationary.gravity).norm() < 1.0e-12,
    "zero-velocity bias must equal gravity");
  const Eigen::Vector3d expected_force =
    state.base_orientation.conjugate() * Eigen::Vector3d(0, 0, 9.81 * stationary.total_mass);
  require((stationary.gravity.head<3>() - expected_force).norm() < 1.0e-10,
    "gravity expressed in wrong base frame");
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    require(argc == 2, "expected expanded URDF path");
    auto model = RobotModel::from_urdf_file(argv[1]);
    check_legs(model);
    check_floating_base(model);

    rejects([&]() {model.forward_kinematics(static_cast<Leg>(6), Eigen::Vector3d::Zero());});
    rejects([&]() {model.forward_kinematics(Leg::LF, Eigen::Vector3d::Constant(
          std::numeric_limits<double>::quiet_NaN()));});
    rejects([&]() {model.inverse_kinematics(Leg::LF,
          Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()),
          Eigen::Vector3d::Zero());});
    rejects([&]() {
        IkOptions options;
        options.damping = 0.0;
        model.inverse_kinematics(Leg::LF, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), options);
      });
    rejects([&]() {
        RobotState state;
        state.base_orientation.coeffs().setZero();
        model.kinematics(state);
      });
    rejects([&]() {
        RobotState state;
        state.joint_velocities[0] = std::numeric_limits<double>::infinity();
        model.dynamics(state);
      });
    rejects([&]() {RobotModel invalid("<robot xmlns:xacro=\"test\"/>");});

    std::ifstream input(argv[1]);
    std::string xml((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    const std::string name = "lf_foot_link";
    std::size_t offset = 0;
    while ((offset = xml.find(name, offset)) != std::string::npos) {
      xml.replace(offset, name.size(), "missing_foot");
      offset += 12;
    }
    rejects([&]() {RobotModel invalid(xml);});
    std::cout << "Model checks passed: six-leg FK/IK, Jacobians, floating-base dynamics, invalid inputs\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
