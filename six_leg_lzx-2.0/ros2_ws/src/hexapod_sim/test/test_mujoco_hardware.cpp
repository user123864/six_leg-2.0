#include <hexapod_sim/mujoco_system_hardware.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <hardware_interface/component_parser.hpp>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>

namespace {
void require(bool value, const char * message)
{if (!value) {throw std::runtime_error(message);}}
void close(double a, double b, const char * message)
{require(std::isfinite(a) && std::abs(a-b) < 1e-11, message);}
}

int main(int argc, char ** argv)
{
  try {
    require(argc == 2, "Expanded URDF argument required");
    std::ifstream stream(argv[1]);
    const std::string xml((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
    const auto parsed = hardware_interface::parse_control_resources_from_urdf(xml);
    require(parsed.size() == 1, "Expected one simulation hardware system");
    const auto info = parsed[0];
    using Callback = hardware_interface::CallbackReturn;
    using Result = hardware_interface::return_type;
    const rclcpp_lifecycle::State lifecycle;
    const rclcpp::Time now(0, 0);
    const rclcpp::Duration period(0, 3000000);  // fixed physics step, even with wall jitter
    hexapod_sim::MujocoSystemHardware hardware;
    require(hardware.on_init(info) == Callback::SUCCESS, "Actual model initialization failed");
    require(hardware.on_configure(lifecycle) == Callback::SUCCESS, "Configure failed");
    auto state = hardware.export_state_interfaces();
    auto command = hardware.export_command_interfaces();
    require(state.size() == 54 && command.size() == 90, "Wrong interface counts");
    require(hardware.on_activate(lifecycle) == Callback::SUCCESS, "Activate failed");

    // Independent direct MuJoCo integration is the numeric oracle. A loopback
    // implementation cannot pass this comparison of position, velocity and force.
    const auto path = ament_index_cpp::get_package_share_directory("hexapod_description") +
      "/mujoco/hexapod_dynamic.xml";
    char error[2048]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
      mj_loadXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
    require(m != nullptr, error);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
    require(d != nullptr, "Reference data allocation failed");
    mj_resetDataKeyframe(m.get(), d.get(), mj_name2id(m.get(), mjOBJ_KEY, "stand"));
    mj_forward(m.get(), d.get());
    const auto & names = hexapod_safety::joint_names();
    std::array<int, 18> q{}, v{}, control{}, output{};
    std::array<double, 18> desired{};
    for (std::size_t i = 0; i < names.size(); ++i) {
      const int j = mj_name2id(m.get(), mjOBJ_JOINT, names[i]);
      q[i] = m->jnt_qposadr[j]; v[i] = m->jnt_dofadr[j];
      const int a = mj_name2id(m.get(), mjOBJ_ACTUATOR, (std::string(names[i])+"_motor").c_str());
      control[i] = output[i] = a;
#if mjVERSION_HEADER == 3011000
      control[i] = m->actuator_ctrladr[a];
      output[i] = m->actuator_outadr[a];
#endif
      desired[i] = d->qpos[q[i]];
      close(state[3*i].get_value(), desired[i], "Stand mapping mismatch");
    }
    require(hardware.write(now, period) == Result::OK, "Idle write failed");
    hardware.read(now, period);
    for (std::size_t i = 0; i < names.size(); ++i) {
      close(state[3*i].get_value(), desired[i], "Startup must wait at stand");
    }
    desired[0] += 0.05;
    for (std::size_t i = 0; i < names.size(); ++i) {
      command[5*i].set_value(desired[i]);
      command[5*i+1].set_value(0.0);
      command[5*i+2].set_value(i == 0 ? 0.25 : 0.0);
      command[5*i+3].set_value(60.0);
      command[5*i+4].set_value(1.5);
    }
    for (int step = 0; step < 20; ++step) {
      for (std::size_t i = 0; i < names.size(); ++i) {
        d->ctrl[control[i]] = std::clamp(60*(desired[i]-d->qpos[q[i]]) -
          1.5*d->qvel[v[i]] + (i == 0 ? 0.25 : 0.0), -7.0, 7.0);
      }
      mj_step(m.get(), d.get());
      require(hardware.write(now, period) == Result::OK, "Physics write failed");
      require(hardware.read(now, period) == Result::OK, "Physics read failed");
      for (std::size_t i = 0; i < names.size(); ++i) {
        close(state[3*i].get_value(), d->qpos[q[i]], "Position differs from physics oracle");
        close(state[3*i+1].get_value(), d->qvel[v[i]], "Velocity differs from physics oracle");
        close(state[3*i+2].get_value(), d->actuator_force[output[i]], "Effort differs from actuator force");
      }
    }
    require(std::abs(state[0].get_value()) > 1e-5, "Commanded joint did not move");
    require(std::abs(state[0].get_value()-desired[0]) > 1e-6, "Expected physical tracking error");
    for (auto & item : command) {item.set_value(0.0);}
    require(hardware.write(now, period) == Result::OK, "Zero-torque step failed");
    hardware.read(now, period);
    for (std::size_t i = 0; i < names.size(); ++i) {
      close(state[3*i+2].get_value(), 0.0, "Zero command must remove actual motor force");
    }
    require(std::abs(state[0].get_value()) > 1e-5, "Zero torque must not reset joint position");
    command[3].set_value(std::numeric_limits<double>::quiet_NaN());
    require(hardware.write(now, period) == Result::ERROR, "NaN must fail explicitly");
    require(hardware.write(now, period) == Result::ERROR, "Fault must remain until reconfigure");
    require(hardware.on_configure(lifecycle) == Callback::SUCCESS, "Reconfigure failed");
    close(state[0].get_value(), 0.0, "Reconfigure must restore stand");

    auto bad = info;
    std::swap(bad.joints[0], bad.joints[1]);
    hexapod_sim::MujocoSystemHardware wrong_order;
    require(wrong_order.on_init(bad) == Callback::ERROR, "Wrong interface joint order must fail");
    bad = info;
    bad.joints[0].command_interfaces.pop_back();
    hexapod_sim::MujocoSystemHardware missing;
    require(missing.on_init(bad) == Callback::ERROR, "Missing command interface must fail");
    std::cout << "MuJoCo hardware: named mapping, stand, numeric physics, torque feedback, zero torque, invalid command passed\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAILED: " << error.what() << '\n';
    return 1;
  }
}
