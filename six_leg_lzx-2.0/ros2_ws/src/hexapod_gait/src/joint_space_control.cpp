#include <hexapod_gait/joint_space_control.hpp>
#include <Eigen/Cholesky>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <stdexcept>
#include <vector>

namespace hexapod_gait {
hexapod_safety::CommandSet load_joint_gains(const std::string & path)
{
  std::ifstream input(path);
  if (!input) {throw std::invalid_argument("Cannot open joint gains: " + path);}
  using Json = nlohmann::json;
  std::vector<std::set<std::string>> keys;
  const auto data = Json::parse(input, [&keys](int, Json::parse_event_t event, Json & value) {
      if (event == Json::parse_event_t::object_start) {keys.emplace_back();}
      if (event == Json::parse_event_t::key && !keys.back().insert(value.get<std::string>()).second) {
        throw std::invalid_argument("Duplicate joint gains JSON key");
      }
      if (event == Json::parse_event_t::object_end) {keys.pop_back();}
      return true;
    });
  if (!data.is_object() || data.size() != 2 || !data.contains("schema_version") ||
    !data["schema_version"].is_number_integer() || data["schema_version"] != 1 ||
    !data.contains("gains") || !data["gains"].is_object() || data["gains"].size() != 18)
  {throw std::invalid_argument("Invalid complete joint gain schema");}
  hexapod_safety::CommandSet result;
  const auto & names = hexapod_model::joint_names();
  for (std::size_t i = 0; i < names.size(); ++i) {
    const auto & entry = data["gains"].at(names[i]);
    if (!entry.is_object() || entry.size() != 2 || !entry.contains("kp") ||
      !entry.contains("kd") || !entry["kp"].is_number() || !entry["kd"].is_number())
    {throw std::invalid_argument("Expected numeric kp/kd for " + names[i]);}
    result.joints[i].kp = entry["kp"].get<double>();
    result.joints[i].kd = entry["kd"].get<double>();
  }
  if (!hexapod_safety::check_command(result).ok()) {
    throw std::invalid_argument("Joint gains exceed safety bounds");
  }
  return result;
}

FootPositions neutral_feet(hexapod_model::RobotModel & model, const hexapod_model::JointVector & seed)
{
  FootPositions neutral;
  for (int leg = 0; leg < 6; ++leg) {
    neutral[leg] = model.forward_kinematics(static_cast<hexapod_model::Leg>(leg), seed.segment<3>(leg*3));
  }
  return neutral;
}

JointSpaceControl::JointSpaceControl(hexapod_model::RobotModel & model,
  const hexapod_model::JointVector & seed, const hexapod_safety::CommandSet & gains)
: model_(model), seed_(seed), gains_(gains)
{
  if (!seed.allFinite() || !hexapod_safety::check_command(gains).ok()) {
    throw std::invalid_argument("Invalid initial joint seed or gains");
  }
}

JointControlResult JointSpaceControl::compute(const hexapod_model::RobotState & state,
  const Sample & target, const Config & config, bool periodic_support)
{
  JointControlResult result;
  for (int leg = 0; leg < 6; ++leg) {
    const auto id = static_cast<hexapod_model::Leg>(leg);
    const auto solution = model_.inverse_kinematics(id, target.feet[leg].position, seed_.segment<3>(leg*3));
    result.maximum_ik_error = std::max(result.maximum_ik_error, solution.position_error);
    result.ik_ok = result.ik_ok && solution.converged();
    if (!solution.converged()) {continue;}
    seed_.segment<3>(leg*3) = solution.joint_positions;
    const Eigen::Matrix3d jacobian = model_.leg_jacobian(id, solution.joint_positions);
    Eigen::Matrix3d normal = jacobian * jacobian.transpose();
    normal.diagonal().array() += 1e-8;
    const Eigen::Vector3d velocity = jacobian.transpose() * normal.ldlt().solve(target.feet[leg].velocity);
    for (int local = 0; local < 3; ++local) {
      const int i = leg*3+local;
      result.command.joints[i] = {solution.joint_positions[local], velocity[local], 0.0,
        gains_.joints[i].kp, gains_.joints[i].kd};
    }
  }
  const auto dynamics = model_.dynamics(state);
  const auto kinematics = model_.kinematics(state);
  std::array<double, 6> weights{};
  double sum = 0;
  for (int leg = 0; leg < 6; ++leg) {
    if (!target.feet[leg].contact) {continue;}
    double weight = 1;
    if (periodic_support) {
      const double sine = std::sin(3.14159265358979323846 * target.feet[leg].phase / config.duty_factor);
      weight = (1-target.activation) + target.activation*sine*sine;
    }
    weights[leg] = weight;
    sum += weight;
  }
  if (!(sum > 0)) {throw std::runtime_error("No planned support force");}
  for (int joint = 0; joint < 18; ++joint) {
    double effort = dynamics.gravity[6+joint];
    for (int leg = 0; leg < 6; ++leg) {
      const double force = dynamics.total_mass*9.81*weights[leg]/sum;
      effort -= kinematics.contact_jacobian(leg*3+2, joint+6)*force;
    }
    result.command.joints[joint].effort = effort;
  }
  return result;
}
}  // namespace hexapod_gait
