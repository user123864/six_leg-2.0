#ifndef HEXAPOD_CAN__MOTOR_BUS_CONFIG_H_
#define HEXAPOD_CAN__MOTOR_BUS_CONFIG_H_

#include "hexapod_can/motor_can_converter.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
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

struct JointCalibration
{
  int direction = 1;
  double motor_zero_rad = 0.0;
  double velocity_limit_rad_s = 0.0;
  double effort_limit_nm = 0.0;
};

// Position limits use the motor firmware frame; calibration transforms them
// into URDF coordinates before intersection with the model limits.
struct MotorOperatingLimits
{
  double position_min_rad = 0.0;
  double position_max_rad = 0.0;
  double kp_max = 500.0;
  double kd_max = 5.0;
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
  std::optional<JointCalibration> calibration;
  std::optional<MotorOperatingLimits> operating_limits;
  bool status_nibble_only = false;

  [[nodiscard]] std::optional<std::pair<double, double>> joint_position_limits() const noexcept;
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
