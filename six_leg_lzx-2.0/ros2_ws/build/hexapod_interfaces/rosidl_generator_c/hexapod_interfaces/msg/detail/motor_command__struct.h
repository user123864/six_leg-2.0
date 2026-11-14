// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from hexapod_interfaces:msg/MotorCommand.idl
// generated code does not contain a copyright notice

#ifndef HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND__STRUCT_H_
#define HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'joint_name'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/MotorCommand in the package hexapod_interfaces.
/**
  * Logical joint name, for example lf_coxa_joint. Hardware CAN IDs stay hidden
  * below this ROS-facing boundary.
 */
typedef struct hexapod_interfaces__msg__MotorCommand
{
  rosidl_runtime_c__String joint_name;
  /// MIT-style servo command fields.
  double position;
  double velocity;
  double effort;
  double kp;
  double kd;
} hexapod_interfaces__msg__MotorCommand;

// Struct for a sequence of hexapod_interfaces__msg__MotorCommand.
typedef struct hexapod_interfaces__msg__MotorCommand__Sequence
{
  hexapod_interfaces__msg__MotorCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} hexapod_interfaces__msg__MotorCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // HEXAPOD_INTERFACES__MSG__DETAIL__MOTOR_COMMAND__STRUCT_H_
