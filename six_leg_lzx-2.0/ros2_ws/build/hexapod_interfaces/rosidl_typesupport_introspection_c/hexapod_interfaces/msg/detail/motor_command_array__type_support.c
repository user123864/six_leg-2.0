// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from hexapod_interfaces:msg/MotorCommandArray.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "hexapod_interfaces/msg/detail/motor_command_array__rosidl_typesupport_introspection_c.h"
#include "hexapod_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "hexapod_interfaces/msg/detail/motor_command_array__functions.h"
#include "hexapod_interfaces/msg/detail/motor_command_array__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `commands`
#include "hexapod_interfaces/msg/motor_command.h"
// Member `commands`
#include "hexapod_interfaces/msg/detail/motor_command__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  hexapod_interfaces__msg__MotorCommandArray__init(message_memory);
}

void hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_fini_function(void * message_memory)
{
  hexapod_interfaces__msg__MotorCommandArray__fini(message_memory);
}

size_t hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__size_function__MotorCommandArray__commands(
  const void * untyped_member)
{
  const hexapod_interfaces__msg__MotorCommand__Sequence * member =
    (const hexapod_interfaces__msg__MotorCommand__Sequence *)(untyped_member);
  return member->size;
}

const void * hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__get_const_function__MotorCommandArray__commands(
  const void * untyped_member, size_t index)
{
  const hexapod_interfaces__msg__MotorCommand__Sequence * member =
    (const hexapod_interfaces__msg__MotorCommand__Sequence *)(untyped_member);
  return &member->data[index];
}

void * hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__get_function__MotorCommandArray__commands(
  void * untyped_member, size_t index)
{
  hexapod_interfaces__msg__MotorCommand__Sequence * member =
    (hexapod_interfaces__msg__MotorCommand__Sequence *)(untyped_member);
  return &member->data[index];
}

void hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__fetch_function__MotorCommandArray__commands(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const hexapod_interfaces__msg__MotorCommand * item =
    ((const hexapod_interfaces__msg__MotorCommand *)
    hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__get_const_function__MotorCommandArray__commands(untyped_member, index));
  hexapod_interfaces__msg__MotorCommand * value =
    (hexapod_interfaces__msg__MotorCommand *)(untyped_value);
  *value = *item;
}

void hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__assign_function__MotorCommandArray__commands(
  void * untyped_member, size_t index, const void * untyped_value)
{
  hexapod_interfaces__msg__MotorCommand * item =
    ((hexapod_interfaces__msg__MotorCommand *)
    hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__get_function__MotorCommandArray__commands(untyped_member, index));
  const hexapod_interfaces__msg__MotorCommand * value =
    (const hexapod_interfaces__msg__MotorCommand *)(untyped_value);
  *item = *value;
}

bool hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__resize_function__MotorCommandArray__commands(
  void * untyped_member, size_t size)
{
  hexapod_interfaces__msg__MotorCommand__Sequence * member =
    (hexapod_interfaces__msg__MotorCommand__Sequence *)(untyped_member);
  hexapod_interfaces__msg__MotorCommand__Sequence__fini(member);
  return hexapod_interfaces__msg__MotorCommand__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_member_array[2] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(hexapod_interfaces__msg__MotorCommandArray, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "commands",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(hexapod_interfaces__msg__MotorCommandArray, commands),  // bytes offset in struct
    NULL,  // default value
    hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__size_function__MotorCommandArray__commands,  // size() function pointer
    hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__get_const_function__MotorCommandArray__commands,  // get_const(index) function pointer
    hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__get_function__MotorCommandArray__commands,  // get(index) function pointer
    hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__fetch_function__MotorCommandArray__commands,  // fetch(index, &value) function pointer
    hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__assign_function__MotorCommandArray__commands,  // assign(index, value) function pointer
    hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__resize_function__MotorCommandArray__commands  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_members = {
  "hexapod_interfaces__msg",  // message namespace
  "MotorCommandArray",  // message name
  2,  // number of fields
  sizeof(hexapod_interfaces__msg__MotorCommandArray),
  hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_member_array,  // message members
  hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_init_function,  // function to initialize message memory (memory has to be allocated)
  hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_type_support_handle = {
  0,
  &hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_hexapod_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, hexapod_interfaces, msg, MotorCommandArray)() {
  hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, hexapod_interfaces, msg, MotorCommand)();
  if (!hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_type_support_handle.typesupport_identifier) {
    hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &hexapod_interfaces__msg__MotorCommandArray__rosidl_typesupport_introspection_c__MotorCommandArray_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
