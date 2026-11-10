// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from hexapod_interfaces:msg/MotorCommandArray.idl
// generated code does not contain a copyright notice

#ifndef HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND_ARRAY__STRUCT_H_
#define HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND_ARRAY__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'commands'
#include "hexapod_interfaces/msg/detail/motor_command__struct.h"

/// Struct defined in msg/MotorCommandArray in the package hexapod_interfaces.
/**
  * A complete, atomic command for all 18 motors.
 */
typedef struct hexapod_interfaces__msg__MotorCommandArray
{
  std_msgs__msg__Header header;
  hexapod_interfaces__msg__MotorCommand__Sequence commands;
} hexapod_interfaces__msg__MotorCommandArray;

// Struct for a sequence of hexapod_interfaces__msg__MotorCommandArray.
typedef struct hexapod_interfaces__msg__MotorCommandArray__Sequence
{
  hexapod_interfaces__msg__MotorCommandArray * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} hexapod_interfaces__msg__MotorCommandArray__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND_ARRAY__STRUCT_H_
