#include "hexapod_model/robot_model.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace hexapod_model;

template<typename Derived>
void write_vector(const Eigen::MatrixBase<Derived> & values)
{
  std::cout << '[';
  for (Eigen::Index i = 0; i < values.size(); ++i) {
    if (i > 0) {std::cout << ',';}
    std::cout << values[i];
  }
  std::cout << ']';
}

template<typename Derived>
void write_matrix(const Eigen::MatrixBase<Derived> & values)
{
  std::cout << '[';
  for (Eigen::Index row = 0; row < values.rows(); ++row) {
    if (row > 0) {std::cout << ',';}
    write_vector(values.row(row).transpose().eval());
  }
  std::cout << ']';
}

int main(int argc, char ** argv)
{
  try {
    if (argc != 2) {throw std::invalid_argument("expected URDF path");}
    auto model = RobotModel::from_urdf_file(argv[1]);
    std::cout << std::setprecision(17) << "{\"joint_names\":[";
    for (int joint = 0; joint < kJointCount; ++joint) {
      if (joint > 0) {std::cout << ',';}
      std::cout << '\"' << joint_names()[joint] << '\"';
    }
    std::cout << "],\"cases\":[";
    for (int sample = 0; sample < 5; ++sample) {
      RobotState state;
      state.base_position << 0.1 * sample, -0.04 * sample, 0.35;
      state.base_orientation = Eigen::AngleAxisd(0.13 * sample, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(-0.07 * sample, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(0.05 * sample, Eigen::Vector3d::UnitX());
      state.base_linear_velocity << 0.03 * sample, -0.02 * sample, 0.01 * sample;
      state.base_angular_velocity << -0.02 * sample, 0.04 * sample, 0.03 * sample;
      for (int joint = 0; joint < kJointCount; ++joint) {
        state.joint_positions[joint] = 0.35 * std::sin(0.5 * joint + sample);
        state.joint_velocities[joint] = 0.1 * sample * std::cos(0.4 * joint);
      }
      const auto kinematics = model.kinematics(state);
      const auto dynamics = model.dynamics(state);
      GeneralizedVector velocity;
      velocity << state.base_linear_velocity, state.base_angular_velocity, state.joint_velocities;
      if (sample > 0) {std::cout << ',';}
      std::cout << "{\"base_position\":";
      write_vector(state.base_position);
      std::cout << ",\"base_quaternion_xyzw\":";
      write_vector(state.base_orientation.coeffs());
      std::cout << ",\"joints\":";
      write_vector(state.joint_positions);
      std::cout << ",\"velocity\":";
      write_vector(velocity);
      std::cout << ",\"feet\":[";
      for (int leg = 0; leg < kLegCount; ++leg) {
        if (leg > 0) {std::cout << ',';}
        write_vector(kinematics.foot_positions[leg]);
      }
      std::cout << "],\"jacobian\":";
      write_matrix(kinematics.contact_jacobian);
      std::cout << ",\"contact_bias\":";
      write_vector(kinematics.contact_bias_acceleration);
      std::cout << ",\"mass\":";
      write_matrix(dynamics.mass_matrix);
      std::cout << ",\"bias\":";
      write_vector(dynamics.nonlinear_effects);
      std::cout << ",\"gravity\":";
      write_vector(dynamics.gravity);
      std::cout << ",\"com\":";
      write_vector(dynamics.center_of_mass);
      std::cout << ",\"total_mass\":" << dynamics.total_mass << '}';
    }
    std::cout << "]}\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
