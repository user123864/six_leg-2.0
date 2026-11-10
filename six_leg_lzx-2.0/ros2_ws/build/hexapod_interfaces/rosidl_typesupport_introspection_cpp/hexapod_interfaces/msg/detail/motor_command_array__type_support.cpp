// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from hexapod_interfaces:msg/MotorCommandArray.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "hexapod_interfaces/msg/detail/motor_command_array__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace hexapod_interfaces
{

namespace msg
{

namespace rosidl_typesupport_introspection_cpp
{

void MotorCommandArray_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) hexapod_interfaces::msg::MotorCommandArray(_init);
}

void MotorCommandArray_fini_function(void * message_memory)
{
  auto typed_message = static_cast<hexapod_interfaces::msg::MotorCommandArray *>(message_memory);
  typed_message->~MotorCommandArray();
}

size_t size_function__MotorCommandArray__commands(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<hexapod_interfaces::msg::MotorCommand> *>(untyped_member);
  return member->size();
}

const void * get_const_function__MotorCommandArray__commands(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<hexapod_interfaces::msg::MotorCommand> *>(untyped_member);
  return &member[index];
}

void * get_function__MotorCommandArray__commands(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<hexapod_interfaces::msg::MotorCommand> *>(untyped_member);
  return &member[index];
}

void fetch_function__MotorCommandArray__commands(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const hexapod_interfaces::msg::MotorCommand *>(
    get_const_function__MotorCommandArray__commands(untyped_member, index));
  auto & value = *reinterpret_cast<hexapod_interfaces::msg::MotorCommand *>(untyped_value);
  value = item;
}

void assign_function__MotorCommandArray__commands(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<hexapod_interfaces::msg::MotorCommand *>(
    get_function__MotorCommandArray__commands(untyped_member, index));
  const auto & value = *reinterpret_cast<const hexapod_interfaces::msg::MotorCommand *>(untyped_value);
  item = value;
}

void resize_function__MotorCommandArray__commands(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<hexapod_interfaces::msg::MotorCommand> *>(untyped_member);
  member->resize(size);
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember MotorCommandArray_message_member_array[2] = {
  {
    "header",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<std_msgs::msg::Header>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(hexapod_interfaces::msg::MotorCommandArray, header),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "commands",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<hexapod_interfaces::msg::MotorCommand>(),  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(hexapod_interfaces::msg::MotorCommandArray, commands),  // bytes offset in struct
    nullptr,  // default value
    size_function__MotorCommandArray__commands,  // size() function pointer
    get_const_function__MotorCommandArray__commands,  // get_const(index) function pointer
    get_function__MotorCommandArray__commands,  // get(index) function pointer
    fetch_function__MotorCommandArray__commands,  // fetch(index, &value) function pointer
    assign_function__MotorCommandArray__commands,  // assign(index, value) function pointer
    resize_function__MotorCommandArray__commands  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers MotorCommandArray_message_members = {
  "hexapod_interfaces::msg",  // message namespace
  "MotorCommandArray",  // message name
  2,  // number of fields
  sizeof(hexapod_interfaces::msg::MotorCommandArray),
  MotorCommandArray_message_member_array,  // message members
  MotorCommandArray_init_function,  // function to initialize message memory (memory has to be allocated)
  MotorCommandArray_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t MotorCommandArray_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &MotorCommandArray_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace msg

}  // namespace hexapod_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<hexapod_interfaces::msg::MotorCommandArray>()
{
  return &::hexapod_interfaces::msg::rosidl_typesupport_introspection_cpp::MotorCommandArray_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, hexapod_interfaces, msg, MotorCommandArray)() {
  return &::hexapod_interfaces::msg::rosidl_typesupport_introspection_cpp::MotorCommandArray_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif
