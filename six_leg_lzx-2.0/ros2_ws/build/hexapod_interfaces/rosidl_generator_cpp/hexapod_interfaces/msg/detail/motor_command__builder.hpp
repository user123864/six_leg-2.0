// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from hexapod_interfaces:msg/MotorCommand.idl
// generated code does not contain a copyright notice

#ifndef HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND__BUILDER_HPP_
#define HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "hexapod_interfaces/msg/detail/motor_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace hexapod_interfaces
{

namespace msg
{

namespace builder
{

class Init_MotorCommand_kd
{
public:
  explicit Init_MotorCommand_kd(::hexapod_interfaces::msg::MotorCommand & msg)
  : msg_(msg)
  {}
  ::hexapod_interfaces::msg::MotorCommand kd(::hexapod_interfaces::msg::MotorCommand::_kd_type arg)
  {
    msg_.kd = std::move(arg);
    return std::move(msg_);
  }

private:
  ::hexapod_interfaces::msg::MotorCommand msg_;
};

class Init_MotorCommand_kp
{
public:
  explicit Init_MotorCommand_kp(::hexapod_interfaces::msg::MotorCommand & msg)
  : msg_(msg)
  {}
  Init_MotorCommand_kd kp(::hexapod_interfaces::msg::MotorCommand::_kp_type arg)
  {
    msg_.kp = std::move(arg);
    return Init_MotorCommand_kd(msg_);
  }

private:
  ::hexapod_interfaces::msg::MotorCommand msg_;
};

class Init_MotorCommand_effort
{
public:
  explicit Init_MotorCommand_effort(::hexapod_interfaces::msg::MotorCommand & msg)
  : msg_(msg)
  {}
  Init_MotorCommand_kp effort(::hexapod_interfaces::msg::MotorCommand::_effort_type arg)
  {
    msg_.effort = std::move(arg);
    return Init_MotorCommand_kp(msg_);
  }

private:
  ::hexapod_interfaces::msg::MotorCommand msg_;
};

class Init_MotorCommand_velocity
{
public:
  explicit Init_MotorCommand_velocity(::hexapod_interfaces::msg::MotorCommand & msg)
  : msg_(msg)
  {}
  Init_MotorCommand_effort velocity(::hexapod_interfaces::msg::MotorCommand::_velocity_type arg)
  {
    msg_.velocity = std::move(arg);
    return Init_MotorCommand_effort(msg_);
  }

private:
  ::hexapod_interfaces::msg::MotorCommand msg_;
};

class Init_MotorCommand_position
{
public:
  explicit Init_MotorCommand_position(::hexapod_interfaces::msg::MotorCommand & msg)
  : msg_(msg)
  {}
  Init_MotorCommand_velocity position(::hexapod_interfaces::msg::MotorCommand::_position_type arg)
  {
    msg_.position = std::move(arg);
    return Init_MotorCommand_velocity(msg_);
  }

private:
  ::hexapod_interfaces::msg::MotorCommand msg_;
};

class Init_MotorCommand_joint_name
{
public:
  Init_MotorCommand_joint_name()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MotorCommand_position joint_name(::hexapod_interfaces::msg::MotorCommand::_joint_name_type arg)
  {
    msg_.joint_name = std::move(arg);
    return Init_MotorCommand_position(msg_);
  }

private:
  ::hexapod_interfaces::msg::MotorCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::hexapod_interfaces::msg::MotorCommand>()
{
  return hexapod_interfaces::msg::builder::Init_MotorCommand_joint_name();
}

}  // namespace hexapod_interfaces

#endif  // HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND__BUILDER_HPP_
