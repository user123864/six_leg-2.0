// ROS adapter for the WHEELTEC H30 IMU on top of hexapod_estimation.
//
// The vendor SDK (yesense_std_ros2) owns the serial port and protocol decoding.
// This node owns no I/O beyond one ROS subscription: it converts a standard
// sensor_msgs/Imu into the driver-independent ImuSample boundary and hands it
// to ImuInterface::submit(). Every conversion rule that the interface contract
// cares about is explicit here.

#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <hexapod_estimation/imu_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Steady = std::chrono::steady_clock;
using TimeNs = hexapod_estimation::TimeNs;
using ImuMsg = sensor_msgs::msg::Imu;
using Status = hexapod_estimation::ImuStatus;

// ImuInterface requires all supplied timestamps to share ONE host monotonic
// time domain. std::chrono::steady_clock is that domain for this process.
// The ROS message header uses a different (system/sim) clock, so header.stamp
// is never used as a sample timestamp here.
TimeNs steady_now_ns()
{
  return static_cast<TimeNs>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      Steady::now().time_since_epoch()).count());
}

bool finite3(double x, double y, double z)
{
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

}  // namespace

class H30ImuBridge : public rclcpp::Node
{
public:
  H30ImuBridge()
  : rclcpp::Node("h30_imu_bridge")
  {
    const std::string imu_topic = declare_parameter<std::string>("imu_topic", "/imu/data_raw");
    sensor_frame_ = declare_parameter<std::string>("sensor_frame", "imu_sensor");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    const int timeout_ms = declare_parameter<int>("timeout_ms", 100);
    const double status_hz = declare_parameter<double>("status_hz", 10.0);
    use_specific_force_ = declare_parameter<bool>("use_specific_force", true);
    use_orientation_ = declare_parameter<bool>("use_orientation", false);

    if (imu_topic.empty() || sensor_frame_.empty() || base_frame_.empty() ||
      timeout_ms <= 0 || !std::isfinite(status_hz) || status_hz <= 0.0)
    {
      throw std::invalid_argument("invalid h30_imu_bridge parameters");
    }

    read_mount_parameters();

    hexapod_estimation::ImuConfig config;
    config.sensor_frame = sensor_frame_;
    config.timeout_ns = static_cast<TimeNs>(timeout_ms) * 1000000LL;
    interface_ = std::make_unique<hexapod_estimation::ImuInterface>(config);

    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", rclcpp::QoS(10));
    gyro_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
      "~/gyro_in_base", rclcpp::SensorDataQoS());
    imu_sub_ = create_subscription<ImuMsg>(
      imu_topic, rclcpp::SensorDataQoS(),
      [this](ImuMsg::ConstSharedPtr message) {on_imu(*message);});

    // read() reports cache freshness without refreshing reception timestamps,
    // so a slow status timer can never make stale data look fresh.
    const auto period = std::chrono::milliseconds(
      static_cast<std::int64_t>(1000.0 / status_hz));
    timer_ = create_wall_timer(period, [this]() {publish_status();});

    RCLCPP_INFO(get_logger(),
      "H30 bridge ready: topic=%s sensor_frame=%s base_frame=%s timeout=%d ms "
      "specific_force=%d orientation=%d mount_calibrated=%d",
      imu_topic.c_str(), sensor_frame_.c_str(), base_frame_.c_str(), timeout_ms,
      use_specific_force_ ? 1 : 0, use_orientation_ ? 1 : 0,
      mount_.sensor_to_base ? 1 : 0);
  }

private:
  // Mounting pose is calibration metadata, NOT taken from the URDF placeholder.
  // ImuMount stays unset until an explicit calibrated value is supplied.
  void read_mount_parameters()
  {
    const bool calibrated = declare_parameter<bool>("mount_calibrated", false);
    const auto q = declare_parameter<std::vector<double>>(
      "sensor_to_base_quaternion", std::vector<double>{0.0, 0.0, 0.0, 1.0});
    const bool position_known = declare_parameter<bool>("mount_position_known", false);
    const auto p = declare_parameter<std::vector<double>>(
      "mount_position_in_base", std::vector<double>{0.0, 0.0, 0.0});

    if (q.size() != 4 || !finite3(q[0], q[1], q[2]) || !std::isfinite(q[3])) {
      throw std::invalid_argument("sensor_to_base_quaternion must be [x, y, z, w]");
    }
    if (p.size() != 3 || !finite3(p[0], p[1], p[2])) {
      throw std::invalid_argument("mount_position_in_base must be [x, y, z]");
    }
    if (!calibrated) {return;}

    // Eigen::Quaterniond is constructed as (w, x, y, z), while the SDK's IMU
    // message and this config use ROS order (x, y, z, w).
    const Eigen::Quaterniond rotation(q[3], q[0], q[1], q[2]);
    const double norm = rotation.norm();
    if (!std::isfinite(norm) || norm < 1.0e-6) {
      throw std::invalid_argument("sensor_to_base_quaternion has zero length");
    }
    mount_.sensor_to_base = rotation.normalized();

    // Position is reserved for future accelerometer lever-arm compensation;
    // angular_velocity_in_base() does not use it.
    if (position_known) {
      mount_.position_in_base = Eigen::Vector3d(p[0], p[1], p[2]);
    }
  }

  void on_imu(const ImuMsg & message)
  {
    ++received_;
    const TimeNs now = steady_now_ns();

    hexapod_estimation::ImuSample sample;
    sample.frame_id = message.header.frame_id;
    sample.received_ns = now;  // genuine reception time in the host monotonic domain
    // measured_ns is deliberately left EMPTY. The SDK writes header.stamp at
    // publish time with the ROS clock: it is neither an acquisition time nor a
    // monotonic host time. Inventing a timestamp here would violate the contract.
    sample.angular_velocity = Eigen::Vector3d(
      message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z);

    // The SDK already converts vendor units: gyro deg/s -> rad/s, acc -> m/s^2.
    // Optional fields are only filled when the device actually provides them.
    if (use_specific_force_ &&
      finite3(message.linear_acceleration.x, message.linear_acceleration.y,
        message.linear_acceleration.z))
    {
      sample.specific_force = Eigen::Vector3d(
        message.linear_acceleration.x, message.linear_acceleration.y,
        message.linear_acceleration.z);
    }
    if (use_orientation_) {
      const auto & o = message.orientation;
      if (finite3(o.x, o.y, o.z) && std::isfinite(o.w)) {
        const Eigen::Quaterniond orientation(o.w, o.x, o.y, o.z);
        const double norm = orientation.norm();
        // In IMU/VRU mode, or when quaternion output is disabled in YIS Manager,
        // the SDK publishes (0,0,0,0). Never pass that as a real orientation.
        if (std::isfinite(norm) && std::abs(norm - 1.0) <= 1.0e-3) {
          sample.orientation = orientation.normalized();
        } else {
          ++orientation_skipped_;
        }
      } else {
        ++orientation_skipped_;
      }
    }

    // Single-owner data boundary: the caller handles every rejection explicitly.
    const Status status = interface_->submit(sample, now);
    last_submit_ = status;
    if (status != Status::Ready) {
      ++rejected_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "IMU sample rejected: %s (frame=%s); last accepted cache preserved",
        hexapod_estimation::imu_status_name(status), sample.frame_id.c_str());
      return;
    }
    ++accepted_;

    const auto gyro = hexapod_estimation::angular_velocity_in_base(sample, mount_);
    last_gyro_ = gyro.status;
    if (gyro.status != Status::Ready) {return;}

    geometry_msgs::msg::Vector3Stamped out;
    out.header.stamp = this->now();  // outward-facing ROS header uses the ROS clock
    out.header.frame_id = base_frame_;
    out.vector.x = gyro.angular_velocity.x();
    out.vector.y = gyro.angular_velocity.y();
    out.vector.z = gyro.angular_velocity.z();
    gyro_pub_->publish(out);
  }

  void publish_status()
  {
    const TimeNs now = steady_now_ns();
    const auto snapshot = interface_->read(now);
    std::int64_t age_ms = -1;
    if (snapshot.sample) {
      age_ms = (now - snapshot.sample->received_ns) / 1000000LL;
    }

    std_msgs::msg::String text;
    text.data = "status=" + std::string(hexapod_estimation::imu_status_name(snapshot.status)) +
      " submit=" + std::string(hexapod_estimation::imu_status_name(last_submit_)) +
      " gyro_in_base=" + std::string(hexapod_estimation::imu_status_name(last_gyro_)) +
      " mount=" + (mount_.sensor_to_base ? "calibrated" : "uncalibrated") +
      " frame=" + sensor_frame_ +
      " received=" + std::to_string(received_) +
      " accepted=" + std::to_string(accepted_) +
      " rejected=" + std::to_string(rejected_) +
      " orientation_skipped=" + std::to_string(orientation_skipped_) +
      " age_ms=" + std::to_string(age_ms);
    status_pub_->publish(text);

    if (snapshot.status != Status::Ready) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "IMU cache is %s; check serial link, frame_id and timestamps",
        hexapod_estimation::imu_status_name(snapshot.status));
    }
  }

  std::string sensor_frame_;
  std::string base_frame_;
  bool use_specific_force_ = true;
  bool use_orientation_ = false;
  hexapod_estimation::ImuMount mount_;
  std::unique_ptr<hexapod_estimation::ImuInterface> interface_;
  Status last_submit_ = Status::NoData;
  Status last_gyro_ = Status::MountUncalibrated;
  std::uint64_t received_ = 0;
  std::uint64_t accepted_ = 0;
  std::uint64_t rejected_ = 0;
  std::uint64_t orientation_skipped_ = 0;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr gyro_pub_;
  rclcpp::Subscription<ImuMsg>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<H30ImuBridge>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("h30_imu_bridge"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
