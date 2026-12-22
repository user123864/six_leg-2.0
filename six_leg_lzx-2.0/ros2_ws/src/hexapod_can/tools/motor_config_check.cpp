#include "hexapod_can/motor_bus_config.h"

#include <iostream>
#include <string>

// Offline validation only: this executable neither links nor opens SocketCAN.
int main(int argc, char ** argv)
{
  if (argc < 2 || argc > 3 ||
    (argc == 3 && std::string{argv[2]} != "--require-calibration"))
  {
    std::cerr << "Usage: motor_config_check MOTORS_YAML [--require-calibration]\n";
    return 2;
  }
  std::string error;
  const auto config = hexapod_can::MotorBusConfig::load_yaml(argv[1], &error);
  if (!config) {std::cerr << error << '\n'; return 1;}
  std::size_t calibrated = 0, operating = 0;
  for (const auto & motor : config->motors()) {
    calibrated += motor.calibration.has_value();
    operating += motor.operating_limits.has_value();
  }
  std::cout << "motors=" << config->motors().size() << " operating_limits=" << operating
            << " calibrated=" << calibrated << '\n';
  if (argc == 3 && calibrated != config->motors().size()) {
    std::cerr << "Physical profile is blocked: URDF calibration is incomplete\n";
    return 1;
  }
  return 0;
}
