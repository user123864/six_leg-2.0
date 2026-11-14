// Headless validation adapter. This executable has no ROS or CAN side effects.
#include "hexapod_gait/tripod_gait.hpp"
#include <hexapod_model/robot_model.hpp>
#include <hexapod_safety/safety_supervisor.hpp>

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

hexapod_gait::Sample reference(
  hexapod_gait::TripodGait & gait, const std::string & scenario, double time, double dt)
{
  if (scenario == "lift") {return gait.single_leg_lift(0, time - 1.0, 3.0);}
  hexapod_gait::VelocityCommand command;
  if (scenario == "walk" && time >= 1.0 && time < 7.0) {command.forward = 0.008;}
  return gait.update(dt, command);
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc != 3) {throw std::invalid_argument("Expected expanded URDF path and stand/lift/walk");}
    const std::string scenario = argv[2];
    if (scenario != "stand" && scenario != "lift" && scenario != "walk") {
      throw std::invalid_argument("Unknown offline scenario");
    }
    auto model = hexapod_model::RobotModel::from_urdf_file(argv[1]);
    hexapod_model::JointVector seed;
    std::string line;
    if (!std::getline(std::cin, line)) {throw std::runtime_error("Missing initial joint positions");}
    std::istringstream initial(line);
    for (int joint = 0; joint < 18; ++joint) {
      if (!(initial >> seed[joint])) {throw std::runtime_error("Invalid initial joint vector");}
    }
    hexapod_safety::CommandSet gain_settings;
    for (auto & joint : gain_settings.joints) {
      if (!(initial >> joint.kp >> joint.kd)) {
        throw std::runtime_error("Missing per-joint kp/kd configuration");
      }
    }
    const auto gain_check = hexapod_safety::check_command(gain_settings);
    if (!gain_check.ok()) {
      throw std::invalid_argument("Per-joint gains exceed safety bounds");
    }
    std::string trailing;
    if (initial >> trailing) {throw std::invalid_argument("Unexpected initialization fields");}
    hexapod_gait::FootPositions neutral;
    for (int leg = 0; leg < 6; ++leg) {
      neutral[leg] = model.forward_kinematics(
        static_cast<hexapod_model::Leg>(leg), seed.segment<3>(leg * 3));
    }
    hexapod_gait::Config config;
    config.step_height = 0.008;
    hexapod_gait::TripodGait gait(neutral, config);
    hexapod_safety::SafetySupervisor safety;
    bool initial_arm_attempted = false;
    hexapod_safety::TimeNs previous_time = -1;
    std::cout << std::setprecision(17);

    while (std::getline(std::cin, line)) {
      std::istringstream input(line);
      hexapod_safety::TimeNs now;
      int fault = 0;
      hexapod_model::RobotState state;
      hexapod_safety::Inputs inputs;
      if (!(input >> now >> fault)) {throw std::runtime_error("Invalid offline packet header");}
      for (int i = 0; i < 3; ++i) {input >> state.base_position[i];}
      for (int i = 0; i < 4; ++i) {input >> state.base_orientation.coeffs()[i];}
      for (int i = 0; i < 3; ++i) {input >> state.base_linear_velocity[i];}
      for (int i = 0; i < 3; ++i) {input >> state.base_angular_velocity[i];}
      for (int i = 0; i < 18; ++i) {input >> state.joint_positions[i];}
      for (int i = 0; i < 18; ++i) {input >> state.joint_velocities[i];}
      for (int i = 0; i < 18; ++i) {input >> inputs.joints[i].effort;}
      if (!input || now < 0 || (previous_time >= 0 && now <= previous_time)) {
        throw std::runtime_error("Invalid state packet or non-increasing simulation time");
      }
      const double dt = previous_time < 0 ? 0.002 : (now - previous_time) * 1.0e-9;
      previous_time = now;
      auto target = reference(gait, scenario, now * 1.0e-9, dt);
      if (fault == 4) {target.feet[0].position.x() += 2.0;}

      bool ik_ok = true;
      double maximum_residual = 0.0;
      hexapod_safety::CommandSet command;
      for (int leg = 0; leg < 6; ++leg) {
        const auto id = static_cast<hexapod_model::Leg>(leg);
        const auto solution = model.inverse_kinematics(
          id, target.feet[leg].position, seed.segment<3>(leg * 3));
        maximum_residual = std::max(maximum_residual, solution.position_error);
        ik_ok = ik_ok && solution.converged();
        if (!solution.converged()) {continue;}
        seed.segment<3>(leg * 3) = solution.joint_positions;
        const Eigen::Matrix3d jacobian = model.leg_jacobian(id, solution.joint_positions);
        Eigen::Matrix3d normal = jacobian * jacobian.transpose();
        normal.diagonal().array() += 1.0e-8;
        const Eigen::Vector3d velocity =
          jacobian.transpose() * normal.ldlt().solve(target.feet[leg].velocity);
        for (int local = 0; local < 3; ++local) {
          command.joints[leg * 3 + local] = {
            solution.joint_positions[local], velocity[local], 0.0,
            gain_settings.joints[leg * 3 + local].kp,
            gain_settings.joints[leg * 3 + local].kd};
        }
      }

      // A small quasi-static feedforward for the offline baseline, not WBC.
      // Gravity minus J^T times smoothly shared vertical support forces.
      const auto dynamics = model.dynamics(state);
      const auto kinematics = model.kinematics(state);
      std::array<double, 6> weights{};
      double weight_sum = 0.0;
      for (int leg = 0; leg < 6; ++leg) {
        if (!target.feet[leg].contact) {continue;}
        double window = 1.0;
        if (scenario == "walk") {
          const double sine = std::sin(
            3.14159265358979323846 * target.feet[leg].phase / config.duty_factor);
          window = (1.0 - target.activation) + target.activation * sine * sine;
        }
        weights[leg] = window;
        weight_sum += window;
      }
      if (!(weight_sum > 0.0)) {throw std::runtime_error("No planned support force");}
      for (int joint = 0; joint < 18; ++joint) {
        double effort = dynamics.gravity[6 + joint];
        for (int leg = 0; leg < 6; ++leg) {
          const double force = dynamics.total_mass * 9.81 * weights[leg] / weight_sum;
          effort -= kinematics.contact_jacobian(leg * 3 + 2, joint + 6) * force;
        }
        command.joints[joint].effort = effort;
        inputs.joints[joint].position = state.joint_positions[joint];
        inputs.joints[joint].velocity = state.joint_velocities[joint];
        inputs.joints[joint].available = true;
        inputs.joints[joint].received_ns = now;
      }
      inputs.command.value = command;
      inputs.command.available = true;
      inputs.command.received_ns = now;
      inputs.imu.available = true;
      inputs.imu.received_ns = now;
      for (int i = 0; i < 4; ++i) {
        inputs.imu.orientation_xyzw[i] = state.base_orientation.coeffs()[i];
      }
      if (!ik_ok) {
        inputs.command.value.joints[0].position = std::numeric_limits<double>::quiet_NaN();
      }
      if (fault == 1) {inputs.emergency_stop = true;}
      if (fault == 2) {inputs.joints[9].received_ns = now - 100000001;}
      if (fault == 3) {inputs.command.value.joints[0].kp = -1.0;}
      if (!initial_arm_attempted) {
        // Invoking this headless test explicitly authorizes its synthetic arm.
        // Runtime operator controls are a separate integration task.
        safety.arm(inputs, now);
        initial_arm_attempted = true;
      }
      const auto decision = safety.evaluate(inputs, now);
      std::cout << static_cast<int>(decision.state) << ' '
                << hexapod_safety::fault_name(decision.violation.fault) << ' '
                << decision.violation.joint << ' ' << ik_ok << ' '
                << decision.disable_requested << ' ' << target.activation;
      for (const auto & joint : decision.output.joints) {
        std::cout << ' ' << joint.position << ' ' << joint.velocity << ' '
                  << joint.effort << ' ' << joint.kp << ' ' << joint.kd;
      }
      for (const auto & foot : target.feet) {std::cout << ' ' << foot.contact;}
      std::cout << ' ' << maximum_residual << std::endl;
    }
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
