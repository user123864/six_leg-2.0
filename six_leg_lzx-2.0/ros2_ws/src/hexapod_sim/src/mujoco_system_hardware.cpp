#include "hexapod_sim/mujoco_system_hardware.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <mujoco/mujoco.h>
#include <hexapod_interfaces/msg/sim_base_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>

static_assert((mjVERSION_HEADER >= 330 && mjVERSION_HEADER < 340) ||
  mjVERSION_HEADER == 3011000, "hexapod_sim supports MuJoCo 3.3.x and 3.11.0 headers");

namespace hexapod_sim {
namespace {
constexpr double kStep = 0.002;
const auto kLogger = rclcpp::get_logger("hexapod_mujoco_hardware");
void require(bool condition, const std::string & message)
{
  if (!condition) {throw std::runtime_error(message);}
}
bool near(double a, double b) {return std::abs(a - b) < 1e-9;}

template<std::size_t N>
bool interfaces_match(
  const std::vector<hardware_interface::InterfaceInfo> & actual,
  const std::array<const char *, N> & expected)
{
  std::set<std::string> names;
  for (const auto & item : actual) {names.insert(item.name);}
  return actual.size() == N && names == std::set<std::string>(expected.begin(), expected.end());
}
}  // namespace

struct MujocoSystemHardware::Simulation {
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
  std::array<int, 18> q{}, v{}, control{}, output{};
  int stand = -1;
  rclcpp::Node::SharedPtr truth_node;
  rclcpp::Publisher<hexapod_interfaces::msg::SimBaseState>::SharedPtr truth_publisher;
};

MujocoSystemHardware::MujocoSystemHardware() = default;
MujocoSystemHardware::~MujocoSystemHardware() = default;

hardware_interface::CallbackReturn MujocoSystemHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  using Return = hardware_interface::CallbackReturn;
  if (SystemInterface::on_init(info) != Return::SUCCESS) {return Return::ERROR;}
  try {
    require(mj_version() == mjVERSION_HEADER, "MuJoCo header/library version mismatch");
    const auto & names = hexapod_safety::joint_names();
    require(info_.joints.size() == names.size(), "Expected exactly 18 hardware joints");
    const std::array<const char *, 5> commands{"position", "velocity", "effort", "kp", "kd"};
    const std::array<const char *, 3> states{"position", "velocity", "effort"};
    for (std::size_t i = 0; i < names.size(); ++i) {
      require(info_.joints[i].name == names[i], "Hardware joint order mismatch at " + std::to_string(i));
      require(interfaces_match(info_.joints[i].command_interfaces, commands),
        "Expected five command interfaces for " + info_.joints[i].name);
      require(interfaces_match(info_.joints[i].state_interfaces, states),
        "Expected three state interfaces for " + info_.joints[i].name);
    }
    auto simulation = std::make_unique<Simulation>();
    const auto path = ament_index_cpp::get_package_share_directory("hexapod_description") +
      "/mujoco/hexapod_dynamic.xml";
    char error[2048]{};
    simulation->model.reset(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
    require(simulation->model != nullptr, "Cannot load " + path + ": " + error);
    const auto * m = simulation->model.get();
    require(m->nq == 25 && m->nv == 24 && m->njnt == 19 && m->nu == 18,
      "Expected floating base, 18 hinge joints and 18 actuators");
#if mjVERSION_HEADER == 3011000
    require(m->nactuator == 18 && m->nout == 18, "Expected 18 scalar torque actuators");
#endif
    require(near(m->opt.timestep, kStep) && m->opt.integrator == mjINT_IMPLICITFAST,
      "Expected the canonical 2 ms implicitfast model");
    std::set<int> joints, actuators, controls, outputs;
    const auto & limits = hexapod_safety::default_joint_limits();
    for (std::size_t i = 0; i < names.size(); ++i) {
      const int j = mj_name2id(m, mjOBJ_JOINT, names[i]);
      const auto actuator_name = std::string(names[i]) + "_motor";
      const int a = mj_name2id(m, mjOBJ_ACTUATOR, actuator_name.c_str());
      require(j >= 0 && a >= 0, "Missing joint/actuator mapping for " + std::string(names[i]));
      require(joints.insert(j).second && actuators.insert(a).second, "Duplicate MuJoCo mapping");
      int control = a, output = a;
#if mjVERSION_HEADER == 3011000
      require(m->actuator_ctrlnum[a] == 1 && m->actuator_outnum[a] == 1,
        "Expected one control and one force output per torque motor");
      control = m->actuator_ctrladr[a];
      output = m->actuator_outadr[a];
#endif
      require(control >= 0 && control < 18 && output >= 0 && output < 18 &&
        controls.insert(control).second && outputs.insert(output).second,
        "Invalid or duplicate scalar motor control/output addresses");
      require(m->jnt_type[j] == mjJNT_HINGE && m->jnt_limited[j] &&
        near(m->jnt_range[2*j], limits[i].position_min) &&
        near(m->jnt_range[2*j+1], limits[i].position_max), "Joint limits differ from safety/URDF");
      require(m->jnt_actfrclimited[j] && !m->jnt_actgravcomp[j] &&
        near(m->jnt_actfrcrange[2*j], -limits[i].effort_max) &&
        near(m->jnt_actfrcrange[2*j+1], limits[i].effort_max),
        "Joint actuator-force limits must match the individual torque motors");
      require(m->actuator_trntype[a] == mjTRN_JOINT && m->actuator_trnid[2*a] == j &&
        m->actuator_dyntype[a] == mjDYN_NONE && m->actuator_gaintype[a] == mjGAIN_FIXED &&
        m->actuator_biastype[a] == mjBIAS_NONE && near(m->actuator_gainprm[mjNGAIN*a], 1.0),
        "Expected a direct torque motor for " + std::string(names[i]));
      for (int k = 0; k < 6; ++k) {
        require(near(m->actuator_gear[6*output+k], k == 0 ? 1.0 : 0.0), "Expected unit joint gear");
      }
      require(m->actuator_ctrllimited[control] && m->actuator_forcelimited[a] &&
        near(m->actuator_ctrlrange[2*control], -limits[i].effort_max) &&
        near(m->actuator_ctrlrange[2*control+1], limits[i].effort_max) &&
        near(m->actuator_forcerange[2*a], -limits[i].effort_max) &&
        near(m->actuator_forcerange[2*a+1], limits[i].effort_max),
        "Actuator torque ranges differ from the 7 N*m safety limits");
      simulation->q[i] = m->jnt_qposadr[j];
      simulation->v[i] = m->jnt_dofadr[j];
      simulation->control[i] = control;
      simulation->output[i] = output;
    }
    simulation->stand = mj_name2id(m, mjOBJ_KEY, "stand");
    require(simulation->stand >= 0, "Missing stand keyframe");
    simulation->data.reset(mj_makeData(m));
    require(simulation->data != nullptr, "Cannot allocate MuJoCo data");
    mj_resetDataKeyframe(m, simulation->data.get(), simulation->stand);
    for (std::size_t i = 0; i < names.size(); ++i) {
      const double position = simulation->data->qpos[simulation->q[i]];
      require(std::isfinite(position) && position >= limits[i].position_min &&
        position <= limits[i].position_max, "Stand keyframe exceeds joint position limits");
    }
    sim_ = std::move(simulation);
    RCLCPP_INFO(kLogger, "Loaded MuJoCo %s from %s; 18 named motors, fixed 2 ms step",
      mj_versionString(), path.c_str());
    return Return::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(kLogger, "MuJoCo initialization failed: %s", error.what());
    return Return::ERROR;
  }
}

hardware_interface::CallbackReturn MujocoSystemHardware::on_configure(const rclcpp_lifecycle::State &)
{
  if (!sim_) {return hardware_interface::CallbackReturn::ERROR;}
  active_ = started_ = faulted_ = false;
  command_ = {};
  mj_resetDataKeyframe(sim_->model.get(), sim_->data.get(), sim_->stand);
  mj_forward(sim_->model.get(), sim_->data.get());
  copy_state();
  const auto truth = info_.hardware_parameters.find("publish_base_truth");
  if (truth != info_.hardware_parameters.end() && truth->second == "true" && !sim_->truth_node) {
    sim_->truth_node = std::make_shared<rclcpp::Node>("hexapod_sim_truth",
      rclcpp::NodeOptions().use_global_arguments(false).start_parameter_services(false).enable_rosout(false));
    sim_->truth_publisher = sim_->truth_node->create_publisher<hexapod_interfaces::msg::SimBaseState>(
      "/hexapod_sim/base_state", rclcpp::SensorDataQoS());
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoSystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
  if (!sim_ || faulted_) {return hardware_interface::CallbackReturn::ERROR;}
  command_ = {};
  active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

void MujocoSystemHardware::stop()
{
  command_ = {};
  active_ = false;
  if (sim_) {
    mju_zero(sim_->data->ctrl, sim_->model->nu);
    // Compute motor force from the zero control, rather than invent feedback.
    mj_fwdActuation(sim_->model.get(), sim_->data.get());
    copy_state();
  }
}

hardware_interface::CallbackReturn MujocoSystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop();
  return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn MujocoSystemHardware::on_shutdown(const rclcpp_lifecycle::State & s)
{return on_deactivate(s);}
hardware_interface::CallbackReturn MujocoSystemHardware::on_error(const rclcpp_lifecycle::State & s)
{return on_deactivate(s);}
hardware_interface::CallbackReturn MujocoSystemHardware::on_cleanup(const rclcpp_lifecycle::State & s)
{
  stop();
  // Keep the validated model so that the lifecycle can configure again.
  return on_configure(s);
}

std::vector<hardware_interface::StateInterface> MujocoSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> result;
  result.reserve(54);
  const auto & names = hexapod_safety::joint_names();
  for (std::size_t i = 0; i < names.size(); ++i) {
    result.emplace_back(names[i], "position", &position_[i]);
    result.emplace_back(names[i], "velocity", &velocity_[i]);
    result.emplace_back(names[i], "effort", &effort_[i]);
  }
  return result;
}

std::vector<hardware_interface::CommandInterface> MujocoSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> result;
  result.reserve(90);
  const auto & names = hexapod_safety::joint_names();
  for (std::size_t i = 0; i < names.size(); ++i) {
    auto & c = command_.joints[i];
    result.emplace_back(names[i], "position", &c.position);
    result.emplace_back(names[i], "velocity", &c.velocity);
    result.emplace_back(names[i], "effort", &c.effort);
    result.emplace_back(names[i], "kp", &c.kp);
    result.emplace_back(names[i], "kd", &c.kd);
  }
  return result;
}

void MujocoSystemHardware::copy_state()
{
  for (std::size_t i = 0; i < position_.size(); ++i) {
    position_[i] = sim_->data->qpos[sim_->q[i]];
    velocity_[i] = sim_->data->qvel[sim_->v[i]];
    // actuator_force is the scalar force actually produced during the most
    // recent mj_step; the validated unit gear makes it joint torque in N*m.
    effort_[i] = sim_->data->actuator_force[sim_->output[i]];
  }
}

hardware_interface::return_type MujocoSystemHardware::fail(const char * error)
{
  RCLCPP_ERROR(kLogger, "MuJoCo control error: %s", error);
  faulted_ = true;
  stop();
  return hardware_interface::return_type::ERROR;
}

hardware_interface::return_type MujocoSystemHardware::read(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!sim_ || faulted_) {return hardware_interface::return_type::ERROR;}
  copy_state();
  if (sim_->truth_publisher) {
    const auto * d = sim_->data.get();
    hexapod_interfaces::msg::SimBaseState message;
    message.header.stamp = time;
    message.header.frame_id = "world";
    message.child_frame_id = "base_link";
    message.simulation_time = d->time;
    message.pose.position.x = d->qpos[0];
    message.pose.position.y = d->qpos[1];
    message.pose.position.z = d->qpos[2];
    message.pose.orientation.w = d->qpos[3];
    message.pose.orientation.x = d->qpos[4];
    message.pose.orientation.y = d->qpos[5];
    message.pose.orientation.z = d->qpos[6];
    double rotation[9], linear[3]{};
    mju_quat2Mat(rotation, d->qpos+3);
    // MuJoCo free-joint translation velocity is world-aligned; angular
    // velocity is local. RobotState requires BOTH velocities in base_link.
    for (int i = 0; i < 3; ++i) {
      for (int k = 0; k < 3; ++k) {linear[i] += rotation[3*k+i]*d->qvel[k];}
    }
    message.twist.linear.x = linear[0];
    message.twist.linear.y = linear[1];
    message.twist.linear.z = linear[2];
    message.twist.angular.x = d->qvel[3];
    message.twist.angular.y = d->qvel[4];
    message.twist.angular.z = d->qvel[5];
    sim_->truth_publisher->publish(message);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoSystemHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!sim_ || faulted_) {return hardware_interface::return_type::ERROR;}
  if (!active_) {return hardware_interface::return_type::OK;}
  const auto check = hexapod_safety::check_command(command_);
  if (!check.ok()) {
    RCLCPP_ERROR(kLogger, "Rejected %s for canonical joint %zu",
      hexapod_safety::fault_name(check.fault), check.joint);
    return fail("invalid or out-of-range hybrid command; reconfigure required");
  }
  for (const auto & c : command_.joints) {
    started_ = started_ || c.kp > 0.0 || c.kd > 0.0 || c.effort != 0.0;
  }
  // Preserve the stand keyframe during controller startup. Once an actuation
  // command starts physics, timeout/zero gains never pause or reset it.
  if (!started_) {return hardware_interface::return_type::OK;}
  const auto & limits = hexapod_safety::default_joint_limits();
  for (std::size_t i = 0; i < position_.size(); ++i) {
    const auto & c = command_.joints[i];
    const double q = sim_->data->qpos[sim_->q[i]], v = sim_->data->qvel[sim_->v[i]];
    const double torque = c.kp * (c.position - q) + c.kd * (c.velocity - v) + c.effort;
    if (!std::isfinite(torque)) {return fail("non-finite computed motor torque");}
    sim_->data->ctrl[sim_->control[i]] = std::clamp(torque, -limits[i].effort_max, limits[i].effort_max);
  }
  const double before = sim_->data->time;
  mj_step(sim_->model.get(), sim_->data.get());
  const auto * d = sim_->data.get();
  if (!near(d->time, before + kStep) || d->warning[mjWARN_BADQPOS].number ||
    d->warning[mjWARN_BADQVEL].number || d->warning[mjWARN_BADQACC].number ||
    d->warning[mjWARN_BADCTRL].number)
  {return fail("MuJoCo integration warning or unexpected time reset");}
  for (int i = 0; i < sim_->model->nq; ++i) {
    if (!std::isfinite(d->qpos[i])) {return fail("non-finite simulated position");}
  }
  for (int i = 0; i < sim_->model->nv; ++i) {
    if (!std::isfinite(d->qvel[i])) {return fail("non-finite simulated velocity");}
  }
  for (int i = 0; i < sim_->model->nu; ++i) {
    if (!std::isfinite(d->actuator_force[i])) {return fail("non-finite actuator force");}
  }
  return hardware_interface::return_type::OK;
}
}  // namespace hexapod_sim

PLUGINLIB_EXPORT_CLASS(hexapod_sim::MujocoSystemHardware, hardware_interface::SystemInterface)
