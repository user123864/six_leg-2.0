#include "robot_model_impl.hpp"

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>

#include <cmath>
#include <fstream>
#include <filesystem>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace hexapod_model {
namespace {

pinocchio::JointIndex parent_joint(const pinocchio::Frame & frame)
{
#if PINOCCHIO_VERSION_AT_LEAST(3, 0, 0)
  return frame.parentJoint;
#else
  return frame.parent;
#endif
}

pinocchio::Model load_model(const std::string & xml)
{
  if (xml.empty() || xml.find("<xacro:") != std::string::npos ||
    xml.find("${") != std::string::npos || xml.find("$(arg") != std::string::npos)
  {
    throw std::invalid_argument("Expected expanded URDF XML, not Xacro");
  }
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(xml, pinocchio::JointModelFreeFlyer(), model);
  if (model.nq != 25 || model.nv != kVelocityCount ||
    model.njoints != static_cast<pinocchio::JointIndex>(kJointCount + 2))
  {
    throw std::invalid_argument("Expected one floating base and 18 single-DOF joints");
  }
  if (!model.existFrame("base_link", pinocchio::BODY)) {
    throw std::invalid_argument("Missing base_link body frame");
  }
  const auto & base = model.frames[model.getFrameId("base_link", pinocchio::BODY)];
  if (parent_joint(base) != 1 || !base.placement.isIdentity()) {
    throw std::invalid_argument("base_link must be the floating-base root body");
  }
  double total_mass = 0.0;
  for (const auto & inertia : model.inertias) {
    if (!std::isfinite(inertia.mass()) || inertia.mass() < 0.0 ||
      !inertia.lever().allFinite() || !inertia.inertia().matrix().allFinite())
    {
      throw std::invalid_argument("Invalid URDF inertial parameters");
    }
    total_mass += inertia.mass();
  }
  if (!(total_mass > 0.0) || !std::isfinite(total_mass)) {
    throw std::invalid_argument("Robot total mass must be finite and positive");
  }
  return model;
}

}  // namespace

const std::array<std::string, kJointCount> & joint_names()
{
  static const std::array<std::string, kJointCount> names{
    "lf_coxa_joint", "lf_femur_joint", "lf_tibia_joint",
    "lm_coxa_joint", "lm_femur_joint", "lm_tibia_joint",
    "lr_coxa_joint", "lr_femur_joint", "lr_tibia_joint",
    "rf_coxa_joint", "rf_femur_joint", "rf_tibia_joint",
    "rm_coxa_joint", "rm_femur_joint", "rm_tibia_joint",
    "rr_coxa_joint", "rr_femur_joint", "rr_tibia_joint"};
  return names;
}

const std::array<std::string, kLegCount> & foot_frame_names()
{
  static const std::array<std::string, kLegCount> names{
    "lf_foot_link", "lm_foot_link", "lr_foot_link",
    "rf_foot_link", "rm_foot_link", "rr_foot_link"};
  return names;
}

RobotModel::Impl::Impl(const std::string & xml)
: model(load_model(xml)),
  data(model),
  q(pinocchio::neutral(model)),
  v(Eigen::VectorXd::Zero(model.nv)),
  zero_acceleration(Eigen::VectorXd::Zero(model.nv)),
  frame_jacobian(6, model.nv)
{
  for (int i = 0; i < 6; ++i) {
    velocity_indices[i] = i;
  }
  for (int i = 0; i < kJointCount; ++i) {
    const auto & name = joint_names()[i];
    if (!model.existJointName(name)) {
      throw std::invalid_argument("Missing joint " + name);
    }
    const auto id = model.getJointId(name);
    const auto & joint = model.joints[id];
    if (joint.nq() != 1 || joint.nv() != 1) {
      throw std::invalid_argument("Joint must be bounded single-DOF: " + name);
    }
    const auto expected_parent = i % 3 == 0 ?
      pinocchio::JointIndex{1} : model.getJointId(joint_names()[i - 1]);
    if (model.parents[id] != expected_parent) {
      throw std::invalid_argument("Unexpected leg joint chain at " + name);
    }
    position_indices[i] = joint.idx_q();
    velocity_indices[i + 6] = joint.idx_v();
    lower_limits[i] = model.lowerPositionLimit[joint.idx_q()];
    upper_limits[i] = model.upperPositionLimit[joint.idx_q()];
    if (!std::isfinite(lower_limits[i]) || !std::isfinite(upper_limits[i]) ||
      lower_limits[i] >= upper_limits[i])
    {
      throw std::invalid_argument("Invalid joint limits at " + name);
    }
  }
  for (int leg = 0; leg < kLegCount; ++leg) {
    const auto & name = foot_frame_names()[leg];
    if (!model.existFrame(name, pinocchio::BODY)) {
      throw std::invalid_argument("Missing foot body frame " + name);
    }
    foot_frames[leg] = model.getFrameId(name, pinocchio::BODY);
    if (parent_joint(model.frames[foot_frames[leg]]) !=
      model.getJointId(joint_names()[leg * 3 + 2]))
    {
      throw std::invalid_argument("Foot frame must belong to its tibia: " + name);
    }
  }
}

void RobotModel::Impl::set_state(const RobotState & state)
{
  const auto norm = state.base_orientation.norm();
  if (!state.base_position.allFinite() || !state.base_orientation.coeffs().allFinite() ||
    !std::isfinite(norm) || std::abs(norm - 1.0) > 1.0e-6 ||
    !state.base_linear_velocity.allFinite() || !state.base_angular_velocity.allFinite() ||
    !state.joint_positions.allFinite() || !state.joint_velocities.allFinite())
  {
    throw std::invalid_argument("State must be finite with a unit base quaternion");
  }
  q.head<3>() = state.base_position;
  q.segment<4>(3) = state.base_orientation.normalized().coeffs();  // x, y, z, w
  v.head<3>() = state.base_linear_velocity;
  v.segment<3>(3) = state.base_angular_velocity;
  for (int i = 0; i < kJointCount; ++i) {
    q[position_indices[i]] = state.joint_positions[i];
    v[velocity_indices[i + 6]] = state.joint_velocities[i];
  }
}

std::size_t RobotModel::Impl::set_leg(Leg leg, const Eigen::Vector3d & angles)
{
  const auto index = static_cast<std::size_t>(leg);
  if (index >= kLegCount || !angles.allFinite()) {
    throw std::invalid_argument("Invalid leg or non-finite joint angles");
  }
  RobotState state;
  state.joint_positions.segment<3>(index * 3) = angles;
  set_state(state);
  return index;
}

RobotModel::RobotModel(const std::string & urdf_xml)
: impl_(std::make_unique<Impl>(urdf_xml))
{
}

RobotModel RobotModel::from_urdf_file(const std::string & path)
{
  std::ifstream input(std::filesystem::u8path(path));
  if (!input) {
    throw std::runtime_error("Cannot open URDF file: " + path);
  }
  return RobotModel(std::string(
      std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()));
}

RobotModel::~RobotModel() = default;
RobotModel::RobotModel(RobotModel &&) noexcept = default;
RobotModel & RobotModel::operator=(RobotModel &&) noexcept = default;

const JointVector & RobotModel::lower_joint_limits() const noexcept
{
  return impl_->lower_limits;
}

const JointVector & RobotModel::upper_joint_limits() const noexcept
{
  return impl_->upper_limits;
}

}  // namespace hexapod_model
