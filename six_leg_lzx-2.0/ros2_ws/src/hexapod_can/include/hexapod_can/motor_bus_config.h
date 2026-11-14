#ifndef HEXAPOD_CAN__MOTOR_BUS_CONFIG_H_
#define HEXAPOD_CAN__MOTOR_BUS_CONFIG_H_

#include "hexapod_can/motor_can_converter.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace hexapod_can {

enum class CanBus : std::uint8_t
{
  kLeft,
  kRight,
};

struct BusEndpointConfig
{
  std::string interface_name;
  std::string expected_adapter_serial;
};

struct MotorAddressConfig
{
  std::size_t index = 0;
  std::string joint_name;
  CanBus bus = CanBus::kLeft;
  std::uint16_t command_id = 0;
  std::uint16_t feedback_id = 0;
  std::string model_name;
  motor_can::MotorLimits limits{};
};

/** Parsed and validated contents of config/motors.yaml. */
class MotorBusConfig
{
public:
  MotorBusConfig(const MotorBusConfig &) = default;
  MotorBusConfig & operator=(const MotorBusConfig &) = default;
  MotorBusConfig(MotorBusConfig &&) noexcept = default;
  MotorBusConfig & operator=(MotorBusConfig &&) noexcept = default;

  [[nodiscard]] static std::optional<MotorBusConfig> load_yaml(
    const std::string & path,
    std::string * error = nullptr);

  [[nodiscard]] const BusEndpointConfig & bus(CanBus bus) const noexcept;
  [[nodiscard]] const std::vector<MotorAddressConfig> & motors() const noexcept;
  [[nodiscard]] const MotorAddressConfig * motor(std::size_t index) const noexcept;
  [[nodiscard]] const MotorAddressConfig * find_feedback(
    CanBus bus,
    std::uint16_t feedback_id) const noexcept;
  [[nodiscard]] std::optional<std::size_t> find_joint(
    const std::string & joint_name) const noexcept;

private:
  MotorBusConfig() = default;

  BusEndpointConfig left_bus_;
  BusEndpointConfig right_bus_;
  std::vector<MotorAddressConfig> motors_;
};

}  // namespace hexapod_can

#endif  // HEXAPOD_CAN__MOTOR_BUS_CONFIG_H_
