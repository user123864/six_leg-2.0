#include "hexapod_gait/tripod_gait.hpp"

#include <Eigen/Geometry>

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace hexapod_gait;
namespace {

int checks = 0;
void require(bool value, const char * message)
{
  ++checks;
  if (!value) {throw std::runtime_error(message);}
}

FootPositions neutral()
{
  return {Eigen::Vector3d(0.22, 0.18, -0.12), Eigen::Vector3d(0, 0.23, -0.12),
    Eigen::Vector3d(-0.22, 0.18, -0.12), Eigen::Vector3d(0.22, -0.18, -0.12),
    Eigen::Vector3d(0, -0.23, -0.12), Eigen::Vector3d(-0.22, -0.18, -0.12)};
}

template<typename Function>
void rejects(Function function)
{
  bool rejected = false;
  try {function();} catch (const std::invalid_argument &) {rejected = true;}
  require(rejected, "invalid input was accepted");
}

Sample settle(TripodGait & gait, const VelocityCommand & command)
{
  Sample result;
  for (int i = 0; i < 3000; ++i) {result = gait.update(0.002, command);}
  return result;
}

void test_standing_and_lift()
{
  TripodGait gait(neutral());
  for (int i = 0; i < 100; ++i) {
    const auto sample = gait.update(0.002, {});
    require(sample.state == MotionState::Standing, "zero command must stand");
    for (std::size_t leg = 0; leg < 6; ++leg) {
      require((sample.feet[leg].position - neutral()[leg]).norm() == 0.0,
        "standing foot position drift");
      require(sample.feet[leg].velocity.isZero(0.0) && sample.feet[leg].contact,
        "standing velocity or contact mismatch");
    }
  }
  for (std::size_t leg = 0; leg < 6; ++leg) {
    for (const double elapsed : {-1.0, 0.0, 1.0, 2.0, 3.0}) {
      const auto sample = gait.single_leg_lift(leg, elapsed, 2.0);
      for (std::size_t other = 0; other < 6; ++other) {
        const auto & foot = sample.feet[other];
        if (elapsed == 1.0 && leg == other) {
          require(std::abs(foot.position.z() - neutral()[other].z() - 0.01) < 1.0e-12,
            "single-leg lift height mismatch");
          require(!foot.contact && foot.velocity.norm() < 1.0e-12, "lift apex mismatch");
        } else {
          require(foot.contact && (foot.position - neutral()[other]).norm() == 0.0,
            "lift changed a support foot or endpoint");
        }
      }
    }
    const double delta = 1.0e-6;
    for (const double t : {0.1, 0.4, 0.9, 1.4, 1.9}) {
      const auto left = gait.single_leg_lift(leg, t - delta, 2.0);
      const auto right = gait.single_leg_lift(leg, t + delta, 2.0);
      const auto middle = gait.single_leg_lift(leg, t, 2.0);
      require(((right.feet[leg].position - left.feet[leg].position) / (2 * delta) -
        middle.feet[leg].velocity).norm() < 1.0e-9, "single-leg lift velocity mismatch");
    }
  }
}

void test_motion()
{
  for (const VelocityCommand command : {
      VelocityCommand{0.015, 0, 0}, {-0.015, 0, 0}, {0, 0.015, 0},
      {0, -0.015, 0}, {0.01, 0.01, 0.04}, {0, 0, 0.04}, {0, 0, -0.04}})
  {
    TripodGait gait(neutral());
    auto previous = settle(gait, command);
    require(previous.state == MotionState::Walking, "constant command did not settle");
    require(std::abs(previous.filtered_command.forward - command.forward) < 1.0e-12 &&
      std::abs(previous.filtered_command.lateral - command.lateral) < 1.0e-12 &&
      std::abs(previous.filtered_command.yaw_rate - command.yaw_rate) < 1.0e-12,
      "unclipped command changed");
    bool saw_swing[6]{};
    for (int i = 0; i < 1100; ++i) {
      const auto sample = gait.update(0.002, command);
      int support = 0;
      for (std::size_t leg = 0; leg < 6; ++leg) {
        const auto & foot = sample.feet[leg];
        support += foot.contact ? 1 : 0;
        saw_swing[leg] = saw_swing[leg] || !foot.contact;
        require(foot.position.allFinite() && foot.velocity.allFinite(), "non-finite reference");
        require(foot.position.z() >= neutral()[leg].z() - 1.0e-12 &&
          foot.position.z() <= neutral()[leg].z() + 0.01 + 1.0e-12, "invalid clearance");
        require((foot.position - previous.feet[leg].position).norm() < 0.001,
          "foot reference jumped");
        if (foot.contact && previous.feet[leg].contact &&
          foot.phase > previous.feet[leg].phase)
        {
          const Eigen::Vector3d expected(
            -command.forward + command.yaw_rate * foot.position.y(),
            -command.lateral - command.yaw_rate * foot.position.x(), 0);
          require((foot.velocity - expected).norm() < 1.0e-8, "stance velocity slips in world");
        }
      }
      require(support >= 3, "tripod schedule lost support");
      require(sample.feet[0].contact == sample.feet[2].contact &&
        sample.feet[2].contact == sample.feet[4].contact, "first tripod lost phase lock");
      require(sample.feet[1].contact == sample.feet[3].contact &&
        sample.feet[3].contact == sample.feet[5].contact, "second tripod lost phase lock");
      previous = sample;
    }
    for (const bool swing : saw_swing) {require(swing, "leg never entered swing");}
  }
}

void test_transitions_and_saturation()
{
  TripodGait gait(neutral());
  const VelocityCommand large{1.0, 0.4, 2.0};
  auto previous = settle(gait, large);
  require(previous.requested_stride_scale < 1.0, "stride limit did not activate");
  require(std::abs(previous.filtered_command.forward - large.forward *
    previous.requested_stride_scale) < 1.0e-12, "common stride scale mismatch");
  require(std::abs(previous.filtered_command.yaw_rate / previous.filtered_command.forward -
    large.yaw_rate / large.forward) < 1.0e-12, "stride limiting changed turn radius");
  for (int i = 0; i < 4000; ++i) {
    VelocityCommand command;
    if (i < 500) {command = {-0.01, 0.005, -0.05};}
    const auto sample = gait.update(0.002, command);
    for (std::size_t leg = 0; leg < 6; ++leg) {
      require((sample.feet[leg].position - previous.feet[leg].position).norm() < 0.002,
        "command reversal or stop jumped");
    }
    if (i == 500) {
      require(sample.state == MotionState::Transitioning, "soft stop reported walking");
    }
    previous = sample;
  }
  require(previous.state == MotionState::Standing, "soft stop did not finish");
  for (std::size_t leg = 0; leg < 6; ++leg) {
    require((previous.feet[leg].position - neutral()[leg]).norm() == 0.0 &&
      previous.feet[leg].velocity.isZero(0.0) && previous.feet[leg].contact,
      "stop did not return to standing");
  }
  settle(gait, {0.01, 0, 0});
  gait.reset();
  require(gait.update(0.002, {}).state == MotionState::Standing, "reset retained motion");

  // Check velocity at every stance/swing boundary and at cycle wrap.
  TripodGait boundary(neutral());
  const VelocityCommand command{0.01, -0.002, 0.02};
  settle(boundary, command);
  constexpr double dt = 1.0e-4;
  auto last = boundary.update(dt, command);
  for (int i = 0; i < 21000; ++i) {
    const auto current = boundary.update(dt, command);
    for (std::size_t leg = 0; leg < 6; ++leg) {
      require((current.feet[leg].velocity - last.feet[leg].velocity).norm() < 1.0e-4,
        "velocity discontinuity at contact switch or cycle wrap");
    }
    last = current;
  }
}

void test_invalid_inputs()
{
  TripodGait gait(neutral());
  rejects([&] {gait.update(0, {});});
  rejects([&] {gait.update(-0.01, {});});
  rejects([&] {gait.update(0.03, {});});
  rejects([&] {gait.update(0.002, {std::numeric_limits<double>::quiet_NaN(), 0, 0});});
  rejects([&] {gait.single_leg_lift(6, 0, 1);});
  rejects([&] {gait.single_leg_lift(0, 0, 0);});
  Config bad;
  bad.duty_factor = 0.4;
  rejects([&] {TripodGait invalid(neutral(), bad);});
  bad = Config{};
  bad.frequency_hz = std::numeric_limits<double>::denorm_min();
  rejects([&] {TripodGait invalid(neutral(), bad);});
  auto feet = neutral();
  feet[0].x() = std::numeric_limits<double>::infinity();
  rejects([&] {TripodGait invalid(feet);});
  auto expected = gait;
  rejects([&] {gait.update(0.002, {0, 0, std::numeric_limits<double>::infinity()});});
  const auto actual = gait.update(0.002, {0.01, 0, 0});
  const auto reference = expected.update(0.002, {0.01, 0, 0});
  require((actual.feet[0].position - reference.feet[0].position).norm() == 0.0,
    "invalid command partially mutated gait state");
}

}  // namespace

int main()
{
  try {
    test_standing_and_lift();
    test_motion();
    test_transitions_and_saturation();
    test_invalid_inputs();
    std::cout << "Tripod gait passed " << checks << " checks\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
