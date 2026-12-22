#include "hexapod_can/motor_bus_config.h"

#include <yaml-cpp/yaml.h>

#include <array>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>

namespace hexapod_can {
namespace {

constexpr std::size_t kExpectedMotorCount = 18;
constexpr std::uint16_t kMaxStandardCanId = 0x7FFU;
constexpr std::array<const char *, kExpectedMotorCount> kExpectedJoints{
  "lf_coxa_joint",
  "lf_femur_joint",
  "lf_tibia_joint",
  "lm_coxa_joint",
  "lm_femur_joint",
  "lm_tibia_joint",
  "lr_coxa_joint",
  "lr_femur_joint",
  "lr_tibia_joint",
  "rf_coxa_joint",
  "rf_femur_joint",
  "rf_tibia_joint",
  "rm_coxa_joint",
  "rm_femur_joint",
  "rm_tibia_joint",
  "rr_coxa_joint",
  "rr_femur_joint",
  "rr_tibia_joint"};

void set_error(std::string * output, const std::string & message)
{
  if (output != nullptr) {
    *output = message;
  }
}

const YAML::Node require_node(
  const YAML::Node & parent,
  const char * key,
  const std::string & context)
{
  const auto node = parent[key];
  if (!node) {
    throw std::runtime_error(context + " is missing '" + key + "'");
  }
  return node;
}

std::uint16_t parse_can_id(const YAML::Node & node, const std::string & context)
{
  if (!node.IsScalar()) {
    throw std::runtime_error(context + " must be a scalar CAN ID");
  }

  const auto text = node.Scalar();
  if (text.empty() || text.front() == '-') {
    throw std::runtime_error(context + " is not a valid CAN ID");
  }

  std::size_t parsed = 0;
  const auto value = std::stoul(text, &parsed, 0);
  if (parsed != text.size() || value > kMaxStandardCanId) {
    throw std::runtime_error(context + " must be an 11-bit CAN ID");
  }
  return static_cast<std::uint16_t>(value);
}

CanBus parse_bus(const YAML::Node & node, const std::string & context)
{
  const auto value = node.as<std::string>();
  if (value == "left") {
    return CanBus::kLeft;
  }
  if (value == "right") {
    return CanBus::kRight;
  }
  throw std::runtime_error(context + " must be 'left' or 'right'");
}

motor_can::MotorLimits parse_limits(
  const YAML::Node & models,
  const std::string & model_name)
{
  const auto model = models[model_name];
  if (!model || !model.IsMap()) {
    throw std::runtime_error("unknown motor model '" + model_name + "'");
  }

  motor_can::MotorLimits limits{
    require_node(model, "position_max_rad", "motor model " + model_name).as<float>(),
    require_node(model, "velocity_max_rad_s", "motor model " + model_name).as<float>(),
    require_node(model, "torque_max_nm", "motor model " + model_name).as<float>()};

  if (!std::isfinite(limits.position_max) || limits.position_max <= 0.0F ||
    !std::isfinite(limits.velocity_max) || limits.velocity_max <= 0.0F ||
    !std::isfinite(limits.torque_max) || limits.torque_max <= 0.0F)
  {
    throw std::runtime_error("motor model '" + model_name + "' has invalid limits");
  }
  return limits;
}

BusEndpointConfig parse_endpoint(const YAML::Node & node, const std::string & name)
{
  if (!node || !node.IsMap()) {
    throw std::runtime_error("bus '" + name + "' is missing or invalid");
  }

  BusEndpointConfig endpoint;
  endpoint.interface_name =
    require_node(node, "interface", "bus " + name).as<std::string>();
  endpoint.expected_adapter_serial =
    require_node(node, "expected_adapter_serial", "bus " + name).as<std::string>();
  if (endpoint.interface_name.empty()) {
    throw std::runtime_error("bus '" + name + "' has an empty interface name");
  }
  return endpoint;
}

}  // namespace

std::optional<MotorBusConfig> MotorBusConfig::load_yaml(
  const std::string & path,
  std::string * error)
{
  try {
    const auto root = YAML::LoadFile(path);
    if (require_node(root, "schema_version", "root").as<int>() != 1) {
      throw std::runtime_error("schema_version must be 1");
    }

    const auto buses = require_node(root, "buses", "root");
    const auto models = require_node(root, "motor_models", "root");
    const auto motors = require_node(root, "motors", "root");
    if (!buses.IsMap() || !models.IsMap() || !motors.IsSequence()) {
      throw std::runtime_error("buses/models/motors have invalid YAML types");
    }
    if (motors.size() != kExpectedMotorCount) {
      throw std::runtime_error("motors.yaml must contain exactly 18 motors");
    }

    MotorBusConfig config;
    config.left_bus_ = parse_endpoint(buses["left"], "left");
    config.right_bus_ = parse_endpoint(buses["right"], "right");
    if (config.left_bus_.interface_name == config.right_bus_.interface_name) {
      throw std::runtime_error("left and right CAN interfaces must be different");
    }

    std::set<std::string> joint_names;
    std::set<std::pair<CanBus, std::uint16_t>> command_ids;
    std::set<std::pair<CanBus, std::uint16_t>> feedback_ids;
    config.motors_.reserve(kExpectedMotorCount);

    for (std::size_t index = 0; index < motors.size(); ++index) {
      const auto node = motors[index];
      const auto context = "motor entry " + std::to_string(index);
      if (!node.IsMap()) {
        throw std::runtime_error(context + " must be a map");
      }

      MotorAddressConfig motor;
      motor.index = require_node(node, "index", context).as<std::size_t>();
      motor.joint_name = require_node(node, "joint", context).as<std::string>();
      motor.bus = parse_bus(require_node(node, "bus", context), context + " bus");
      motor.command_id = parse_can_id(
        require_node(node, "command_id", context), context + " command_id");
      motor.feedback_id = parse_can_id(
        require_node(node, "feedback_id", context), context + " feedback_id");
      motor.model_name = require_node(node, "model", context).as<std::string>();
      motor.limits = parse_limits(models, motor.model_name);
      const auto operating = node["operating_limits"];
      if (operating && !operating.IsNull()) {
        const MotorOperatingLimits value{
          require_node(operating, "position_min_rad", context).as<double>(),
          require_node(operating, "position_max_rad", context).as<double>(),
          require_node(operating, "kp_max", context).as<double>(),
          require_node(operating, "kd_max", context).as<double>()};
        if (!std::isfinite(value.position_min_rad) || !std::isfinite(value.position_max_rad) ||
          value.position_min_rad >= value.position_max_rad ||
          value.position_min_rad < -motor.limits.position_max ||
          value.position_max_rad > motor.limits.position_max ||
          !std::isfinite(value.kp_max) || value.kp_max < 0.0 || value.kp_max > 500.0 ||
          !std::isfinite(value.kd_max) || value.kd_max < 0.0 || value.kd_max > 5.0)
        {
          throw std::runtime_error(context + " has invalid motor operating limits");
        }
        motor.operating_limits = value;
      }
      const auto status_encoding = node["feedback_status_encoding"];
      if (status_encoding) {
        const auto value = status_encoding.as<std::string>();
        if (value != "auto" && value != "status_nibble") {
          throw std::runtime_error(context + " has invalid feedback_status_encoding");
        }
        motor.status_nibble_only = value == "status_nibble";
      }
      const auto calibration = node["calibration"];
      if (calibration && !calibration.IsNull()) {
        const JointCalibration value{
          require_node(calibration, "direction", context).as<int>(),
          require_node(calibration, "motor_zero_rad", context).as<double>(),
          require_node(calibration, "velocity_limit_rad_s", context).as<double>(),
          require_node(calibration, "effort_limit_nm", context).as<double>()};
        if ((value.direction != 1 && value.direction != -1) ||
          !std::isfinite(value.motor_zero_rad) ||
          std::abs(value.motor_zero_rad) > motor.limits.position_max ||
          !std::isfinite(value.velocity_limit_rad_s) || value.velocity_limit_rad_s <= 0.0 ||
          value.velocity_limit_rad_s > motor.limits.velocity_max ||
          !std::isfinite(value.effort_limit_nm) || value.effort_limit_nm <= 0.0 ||
          value.effort_limit_nm > motor.limits.torque_max)
        {
          throw std::runtime_error(context + " has invalid joint calibration");
        }
        motor.calibration = value;
      }

      if (motor.index != index) {
        throw std::runtime_error(context + " index must match its sequence position");
      }
      if (motor.joint_name != kExpectedJoints[index]) {
        throw std::runtime_error(context + " does not match the canonical joint order");
      }
      const auto expected_bus = index < 9 ? CanBus::kLeft : CanBus::kRight;
      if (motor.bus != expected_bus) {
        throw std::runtime_error(context + " is assigned to the wrong CAN bus");
      }
      if (motor.joint_name.empty() || !joint_names.insert(motor.joint_name).second) {
        throw std::runtime_error(context + " has an empty or duplicate joint name");
      }
      if (motor.feedback_id == 0x7FF || motor.command_id == 0x7FF) {
        throw std::runtime_error(context + " uses reserved parameter-service ID 0x7FF");
      }
      if (!command_ids.insert({motor.bus, motor.command_id}).second) {
        throw std::runtime_error(context + " has a duplicate command_id on its bus");
      }
      if (!feedback_ids.insert({motor.bus, motor.feedback_id}).second) {
        throw std::runtime_error(context + " has a duplicate feedback_id on its bus");
      }

      config.motors_.push_back(std::move(motor));
    }

    for (const auto & address : command_ids) {
      if (feedback_ids.count(address) != 0) {
        throw std::runtime_error("Command and feedback IDs must not overlap on the same bus");
      }
    }

    if (error != nullptr) {
      error->clear();
    }
    return config;
  } catch (const std::exception & exception) {
    set_error(error, "Failed to load motor CAN configuration '" + path + "': " + exception.what());
    return std::nullopt;
  }
}

std::optional<std::pair<double, double>> MotorAddressConfig::joint_position_limits() const noexcept
{
  if (!calibration) {return std::nullopt;}
  const auto lower = operating_limits ? operating_limits->position_min_rad : -limits.position_max;
  const auto upper = operating_limits ? operating_limits->position_max_rad : limits.position_max;
  const auto a = calibration->direction * (lower - calibration->motor_zero_rad);
  const auto b = calibration->direction * (upper - calibration->motor_zero_rad);
  return std::pair<double, double>{std::min(a, b), std::max(a, b)};
}

const BusEndpointConfig & MotorBusConfig::bus(CanBus bus) const noexcept
{
  return bus == CanBus::kLeft ? left_bus_ : right_bus_;
}

const std::vector<MotorAddressConfig> & MotorBusConfig::motors() const noexcept
{
  return motors_;
}

const MotorAddressConfig * MotorBusConfig::motor(std::size_t index) const noexcept
{
  return index < motors_.size() ? &motors_[index] : nullptr;
}

const MotorAddressConfig * MotorBusConfig::find_feedback(
  CanBus bus,
  std::uint16_t feedback_id) const noexcept
{
  for (const auto & motor : motors_) {
    if (motor.bus == bus && motor.feedback_id == feedback_id) {
      return &motor;
    }
  }
  return nullptr;
}

std::optional<std::size_t> MotorBusConfig::find_joint(
  const std::string & joint_name) const noexcept
{
  for (const auto & motor : motors_) {
    if (motor.joint_name == joint_name) {
      return motor.index;
    }
  }
  return std::nullopt;
}

}  // namespace hexapod_can
