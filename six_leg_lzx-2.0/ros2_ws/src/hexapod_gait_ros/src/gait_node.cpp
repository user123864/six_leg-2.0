#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <hexapod_gait/joint_space_control.hpp>
#include <hexapod_interfaces/msg/gait_status.hpp>
#include <hexapod_interfaces/msg/motor_command_array.hpp>
#include <hexapod_interfaces/msg/sim_base_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>

namespace {
using Status = hexapod_interfaces::msg::GaitStatus;
using Base = hexapod_interfaces::msg::SimBaseState;
using Odometry = nav_msgs::msg::Odometry;
using Joints = sensor_msgs::msg::JointState;
using Commands = hexapod_interfaces::msg::MotorCommandArray;
using Steady = std::chrono::steady_clock;
double age(Steady::time_point received) {return std::chrono::duration<double>(Steady::now()-received).count();}
std::int64_t stamp(const builtin_interfaces::msg::Time & t)
{
  if (t.sec < 0 || t.nanosec >= 1000000000U) {return 0;}
  return static_cast<std::int64_t>(t.sec) * 1000000000LL + t.nanosec;
}

class GaitNode : public rclcpp::Node {
public:
  GaitNode() : Node("hexapod_gait")
  {
    physical_ = declare_parameter("physical", false);
    base_frame_ = declare_parameter<std::string>("base_reference_frame", physical_ ? "odom" : "world");
    state_skew_ = declare_parameter("state_skew_sec", physical_ ? .05 : .01);
    gains_ = hexapod_gait::load_joint_gains(declare_parameter<std::string>("gains_file",
      ament_index_cpp::get_package_share_directory("hexapod_gait") + "/config/offline_gains.json"));
    state_timeout_ = declare_parameter("state_timeout_sec", .1);
    velocity_timeout_ = declare_parameter("cmd_vel_timeout_sec", .25);
    test_enabled_ = declare_parameter("enable_test_faults", false);
    test_offset_ = declare_parameter("test_ik_offset_x", 0.0);
    if (!std::isfinite(state_timeout_) || state_timeout_ <= 0 ||
      !std::isfinite(velocity_timeout_) || velocity_timeout_ <= 0 ||
      !std::isfinite(state_skew_) || state_skew_ <= 0 || state_skew_ > state_timeout_ ||
      base_frame_.empty() || !std::isfinite(test_offset_) || (!test_enabled_ && test_offset_ != 0) ||
      (physical_ && test_enabled_))
    {throw std::invalid_argument("Invalid gait adapter parameters");}
    config_.step_height = .008;  // same flat-ground regression as the offline bridge
    command_pub_ = create_publisher<Commands>("/motor_command_controller/commands", 10);
    status_pub_ = create_publisher<Status>("~/status", rclcpp::QoS(10).transient_local());
    description_sub_ = create_subscription<std_msgs::msg::String>("/robot_description",
      rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::String::ConstSharedPtr message) {
        if (model_ || faulted_) {return;}
        try {
          const auto plugin = physical_ ?
            R"(<plugin>\s*hexapod_hardware/HexapodSystemHardware\s*</plugin>)" :
            R"(<plugin>\s*hexapod_sim/MujocoSystemHardware\s*</plugin>)";
          const std::regex physical_mode(R"(<param name="can_mode">\s*physical\s*</param>)");
          if (!std::regex_search(message->data, std::regex(plugin)) ||
            (physical_ && !std::regex_search(message->data, physical_mode)))
          {throw std::runtime_error(physical_ ? "physical_plugin_required" : "simulation_plugin_required");}
          model_ = std::make_unique<hexapod_model::RobotModel>(message->data);
        } catch (const std::exception & e) {fault(e.what());}
      });
    joints_sub_ = create_subscription<Joints>("/joint_states", rclcpp::SensorDataQoS(),
      [this](Joints::ConstSharedPtr message) {receive_joints(*message);});
    if (physical_) {
      odometry_sub_ = create_subscription<Odometry>("/odometry/filtered", rclcpp::SensorDataQoS(),
        [this](Odometry::ConstSharedPtr message) {
          receive_base(*message, message->pose.pose, message->twist.twist, 0.0);
        });
      estop_sub_ = create_subscription<std_msgs::msg::Bool>("/hexapod/estop", 1,
        [this](std_msgs::msg::Bool::ConstSharedPtr message) {
          if (message->data) {fault("emergency_stop"); return;}
          estop_received_ = Steady::now();
        });
    } else {
      base_sub_ = create_subscription<Base>("/hexapod_sim/base_state", rclcpp::SensorDataQoS(),
        [this](Base::ConstSharedPtr message) {
          receive_base(*message, message->pose, message->twist, message->simulation_time);
        });
    }
    velocity_sub_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
        const auto & v = *message;
        if (!std::isfinite(v.linear.x) || !std::isfinite(v.linear.y) || !std::isfinite(v.angular.z) ||
          v.linear.z != 0 || v.angular.x != 0 || v.angular.y != 0)
        {
          velocity_ = {}; velocity_seen_ = false;
          RCLCPP_WARN(get_logger(), "Rejected non-finite or non-planar cmd_vel; requesting smooth stop");
          return;
        }
        velocity_ = {v.linear.x, v.linear.y, v.angular.z};
        velocity_received_ = Steady::now(); velocity_seen_ = true;
      });
    parameter_callback_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result; result.successful = true;
        for (const auto & p : parameters) {
          if (p.get_name() != "test_ik_offset_x") {
            result.successful = false; result.reason = "Only test_ik_offset_x may change at runtime"; continue;
          }
          if (!test_enabled_ || p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
            !std::isfinite(p.as_double()) || std::abs(p.as_double()) > 2.0)
          {result.successful = false; result.reason = "Test IK offset requires enable_test_faults and finite +/-2 m";}
        }
        if (result.successful) {
          for (const auto & p : parameters) {
            if (p.get_name() == "test_ik_offset_x") {test_offset_ = p.as_double();}
          }
        }
        return result;
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(physical_ ? 5 : 2), [this] {tick();});
    status(Status::WAITING, physical_ ? "waiting_for_physical_feedback" :
      "waiting_for_fresh_simulation_feedback", false);
  }
private:
  bool valid_stamp(std::int64_t value)
  {
    const double delta = (now().nanoseconds()-value)*1e-9;
    return value > 0 && delta >= -.01 && delta <= state_timeout_;
  }
  void receive_joints(const Joints & message)
  {
    const auto time = stamp(message.header.stamp);
    if (time <= joint_stamp_) {return;}  // duplicates never refresh a watchdog
    if (!valid_stamp(time)) {return;}
    const auto & names = hexapod_model::joint_names();
    if (message.name.size() != 18 || message.position.size() != 18 ||
      message.velocity.size() != 18 || message.effort.size() != 18)
    {if (control_) {fault("invalid_joint_feedback_size");} return;}
    std::array<bool, 18> seen{};
    auto position = state_.joint_positions, velocity = state_.joint_velocities;
    for (std::size_t i = 0; i < 18; ++i) {
      const auto found = std::find(names.begin(), names.end(), message.name[i]);
      if (found == names.end() || !std::isfinite(message.position[i]) ||
        !std::isfinite(message.velocity[i]) || !std::isfinite(message.effort[i]))
      {if (control_) {fault("invalid_joint_feedback");} return;}
      const auto index = std::distance(names.begin(), found);
      if (seen[index]) {if (control_) {fault("duplicate_joint_feedback");} return;}
      seen[index] = true;
      position[index] = message.position[i]; velocity[index] = message.velocity[i];
    }
    state_.joint_positions = position; state_.joint_velocities = velocity;
    joint_stamp_ = time; joint_received_ = Steady::now(); joint_seen_ = true;
  }
  template<typename Message>
  void receive_base(const Message & message, const geometry_msgs::msg::Pose & pose,
    const geometry_msgs::msg::Twist & twist, double simulation_time)
  {
    const auto time = stamp(message.header.stamp);
    if (time <= base_stamp_ || !valid_stamp(time)) {return;}
    const auto & p = pose.position; const auto & q = pose.orientation;
    const auto & v = twist.linear; const auto & w = twist.angular;
    const Eigen::Quaterniond orientation(q.w,q.x,q.y,q.z);
    if (message.header.frame_id != base_frame_ || message.child_frame_id != "base_link" ||
      !Eigen::Vector3d(p.x,p.y,p.z).allFinite() || !orientation.coeffs().allFinite() ||
      std::abs(orientation.norm()-1) > 1e-6 || !Eigen::Vector3d(v.x,v.y,v.z).allFinite() ||
      !Eigen::Vector3d(w.x,w.y,w.z).allFinite() || !std::isfinite(simulation_time) ||
      simulation_time < 0 || (base_seen_ && simulation_time < simulation_time_-1e-9))
    {if (control_) {fault(physical_ ? "invalid_odometry" : "invalid_simulation_base_state");} return;}
    state_.base_position = {p.x,p.y,p.z}; state_.base_orientation = orientation;
    state_.base_linear_velocity = {v.x,v.y,v.z}; state_.base_angular_velocity = {w.x,w.y,w.z};
    simulation_time_ = simulation_time;
    base_stamp_ = time; base_received_ = Steady::now(); base_seen_ = true;
  }
  void status(std::uint8_t state, const std::string & reason, bool published,
    const hexapod_gait::Sample * sample = nullptr, double residual = 0)
  {
    Status message; message.header.stamp = now(); message.header.frame_id = "base_link";
    message.simulation_time = simulation_time_; message.state = state;
    message.reason = reason; message.command_published = published;
    message.maximum_ik_error = residual;
    if (sample) {
      message.activation = sample->activation;
      for (std::size_t i = 0; i < 6; ++i) {message.planned_contact[i] = sample->feet[i].contact;}
    }
    status_pub_->publish(message);
  }
  void fault(const std::string & reason, double residual = 0)
  {
    if (faulted_) {return;}
    faulted_ = true;
    if (physical_ && control_) {
      // The physical backend latches a zero-gain frame as a stop request.
      Commands stop;
      stop.header.stamp = now();
      for (const auto & name : hexapod_model::joint_names()) {
        hexapod_interfaces::msg::MotorCommand joint;
        joint.joint_name = name;
        stop.commands.push_back(joint);
      }
      command_pub_->publish(stop);
    }
    RCLCPP_ERROR(get_logger(), "Gait fault: %s; stopped publishing motor commands; restart required", reason.c_str());
    status(Status::FAULTED, reason, false, nullptr, residual);
  }
  void tick()
  {
    if (faulted_) {return;}
    try {
      const bool estop_fresh = !physical_ || (estop_received_ != Steady::time_point{} &&
        age(estop_received_) <= state_timeout_);
      if (!control_) {
        if (!model_ || !estop_fresh || !joint_seen_ || !base_seen_ || age(joint_received_) > state_timeout_ ||
          age(base_received_) > state_timeout_ || command_pub_->get_subscription_count() == 0)
        {return;}
        gait_ = std::make_unique<hexapod_gait::TripodGait>(
          hexapod_gait::neutral_feet(*model_, state_.joint_positions), config_);
        control_ = std::make_unique<hexapod_gait::JointSpaceControl>(*model_, state_.joint_positions, gains_);
        progress_received_ = Steady::now();
        RCLCPP_INFO(get_logger(), "Fresh named joint/base feedback received; entering stand");
      }
      if (!estop_fresh) {fault("estop_feedback_timeout"); return;}
      if (age(joint_received_) > state_timeout_) {fault("joint_feedback_timeout"); return;}
      if (age(base_received_) > state_timeout_) {fault("base_state_timeout"); return;}
      if (age(progress_received_) > state_timeout_) {
        fault(physical_ ? "feedback_pair_timeout" : "simulation_time_stalled"); return;
      }
      if (joint_stamp_ == used_joint_stamp_ || (!physical_ && base_stamp_ == used_base_stamp_) ||
        std::abs(joint_stamp_-base_stamp_)*1e-9 > state_skew_) {return;}
      const bool bootstrap = !physical_ && simulation_time_ <= 1e-9 && used_simulation_time_ <= 1e-9;
      if (bootstrap && !first_ && age(first_command_received_) > .5) {
        fault("simulation_did_not_start"); return;
      }
      const double dt = physical_ ? (first_ ? .005 : age(progress_received_)) :
        (first_ || bootstrap ? .002 : simulation_time_-used_simulation_time_);
      if (!first_ && !bootstrap && dt <= 1e-9) {return;}
      if (!(dt > 0 && dt <= state_timeout_)) {
        fault(physical_ ? "physical_update_gap" : "simulation_update_gap"); return;
      }
      // Always emit a standing frame first, even if cmd_vel was already received.
      const bool velocity_stale = !velocity_seen_ || age(velocity_received_) > velocity_timeout_;
      const auto requested = first_ || bootstrap || velocity_stale ? hexapod_gait::VelocityCommand{} : velocity_;
      // DDS/executor scheduling can skip feedback samples. Advance only the
      // reference clock in bounded substeps; compute one NEW command from the
      // latest actual state. Never replay missed commands or old feedback.
      hexapod_gait::Sample reference;
      const int substeps = static_cast<int>(std::ceil(dt / .002));
      for (int step = 0; step < substeps; ++step) {
        reference = gait_->update(dt / substeps, requested);
      }
      reference.feet[0].position.x() += test_offset_;
      const auto result = control_->compute(state_, reference, config_, true);
      if (!result.ik_ok) {
        fault("ik_failure error_m=" + std::to_string(result.maximum_ik_error), result.maximum_ik_error); return;
      }
      const auto violation = hexapod_safety::check_command(result.command);
      if (!violation.ok()) {fault(std::string("generated_")+hexapod_safety::fault_name(violation.fault)); return;}
      Commands message; message.header.stamp = now();
      const auto & names = hexapod_model::joint_names();
      for (std::size_t i = 0; i < names.size(); ++i) {
        const auto & c = result.command.joints[i];
        hexapod_interfaces::msg::MotorCommand command;
        command.joint_name = names[i]; command.position = c.position; command.velocity = c.velocity;
        command.effort = c.effort; command.kp = c.kp; command.kd = c.kd;
        message.commands.push_back(command);
      }
      command_pub_->publish(message);
      if (first_) {first_command_received_ = Steady::now();}
      const auto mode = reference.state == hexapod_gait::MotionState::Standing ? Status::STANDING :
        reference.state == hexapod_gait::MotionState::Walking ? Status::WALKING : Status::TRANSITIONING;
      status(mode, velocity_stale && mode != Status::STANDING ? "cmd_vel_timeout_smooth_stop" : "healthy",
        true, &reference, result.maximum_ik_error);
      used_joint_stamp_ = joint_stamp_; used_base_stamp_ = base_stamp_;
      used_simulation_time_ = simulation_time_; progress_received_ = Steady::now(); first_ = false;
    } catch (const std::exception & e) {fault(e.what());}
  }
  hexapod_gait::Config config_;
  hexapod_model::RobotState state_;
  hexapod_safety::CommandSet gains_;
  hexapod_gait::VelocityCommand velocity_;
  std::unique_ptr<hexapod_model::RobotModel> model_;
  std::unique_ptr<hexapod_gait::TripodGait> gait_;
  std::unique_ptr<hexapod_gait::JointSpaceControl> control_;
  bool faulted_ = false, joint_seen_ = false, base_seen_ = false, velocity_seen_ = false, first_ = true;
  bool test_enabled_ = false, physical_ = false;
  std::string base_frame_;
  double state_timeout_, state_skew_, velocity_timeout_, test_offset_;
  double simulation_time_ = 0, used_simulation_time_ = 0;
  std::int64_t joint_stamp_ = 0, base_stamp_ = 0, used_joint_stamp_ = 0, used_base_stamp_ = 0;
  Steady::time_point joint_received_, base_received_, velocity_received_, progress_received_, first_command_received_;
  Steady::time_point estop_received_{};
  rclcpp::Publisher<Commands>::SharedPtr command_pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp::Subscription<Joints>::SharedPtr joints_sub_;
  rclcpp::Subscription<Base>::SharedPtr base_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};
}  // namespace
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {rclcpp::spin(std::make_shared<GaitNode>());}
  catch (const std::exception & e) {RCLCPP_FATAL(rclcpp::get_logger("hexapod_gait"), "%s", e.what()); rclcpp::shutdown(); return 1;}
  rclcpp::shutdown(); return 0;
}
