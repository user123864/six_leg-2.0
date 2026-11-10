// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from hexapod_interfaces:msg/MotorCommandArray.idl
// generated code does not contain a copyright notice

#ifndef HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND_ARRAY__BUILDER_HPP_
#define HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND_ARRAY__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "hexapod_interfaces/msg/detail/motor_command_array__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace hexapod_interfaces
{

namespace msg
{

namespace builder
{

class Init_MotorCommandArray_commands
{
public:
  explicit Init_MotorCommandArray_commands(::hexapod_interfaces::msg::MotorCommandArray & msg)
  : msg_(msg)
  {}
  ::hexapod_interfaces::msg::MotorCommandArray commands(::hexapod_interfaces::msg::MotorCommandArray::_commands_type arg)
  {
    msg_.commands = std::move(arg);
    return std::move(msg_);
  }

private:
  ::hexapod_interfaces::msg::MotorCommandArray msg_;
};

class Init_MotorCommandArray_header
{
public:
  Init_MotorCommandArray_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MotorCommandArray_commands header(::hexapod_interfaces::msg::MotorCommandArray::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_MotorCommandArray_commands(msg_);
  }

private:
  ::hexapod_interfaces::msg::MotorCommandArray msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::hexapod_interfaces::msg::MotorCommandArray>()
{
  return hexapod_interfaces::msg::builder::Init_MotorCommandArray_header();
}

}  // namespace hexapod_interfaces

#endif  // HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND_ARRAY__BUILDER_HPP_
