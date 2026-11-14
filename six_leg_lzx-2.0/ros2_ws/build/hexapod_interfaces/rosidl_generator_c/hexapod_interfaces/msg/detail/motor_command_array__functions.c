// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from hexapod_interfaces:msg/MotorCommandArray.idl
// generated code does not contain a copyright notice
#include "hexapod_interfaces/msg/detail/motor_command_array__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `commands`
#include "hexapod_interfaces/msg/detail/motor_command__functions.h"

bool
hexapod_interfaces__msg__MotorCommandArray__init(hexapod_interfaces__msg__MotorCommandArray * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    hexapod_interfaces__msg__MotorCommandArray__fini(msg);
    return false;
  }
  // commands
  if (!hexapod_interfaces__msg__MotorCommand__Sequence__init(&msg->commands, 0)) {
    hexapod_interfaces__msg__MotorCommandArray__fini(msg);
    return false;
  }
  return true;
}

void
hexapod_interfaces__msg__MotorCommandArray__fini(hexapod_interfaces__msg__MotorCommandArray * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // commands
  hexapod_interfaces__msg__MotorCommand__Sequence__fini(&msg->commands);
}

bool
hexapod_interfaces__msg__MotorCommandArray__are_equal(const hexapod_interfaces__msg__MotorCommandArray * lhs, const hexapod_interfaces__msg__MotorCommandArray * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // commands
  if (!hexapod_interfaces__msg__MotorCommand__Sequence__are_equal(
      &(lhs->commands), &(rhs->commands)))
  {
    return false;
  }
  return true;
}

bool
hexapod_interfaces__msg__MotorCommandArray__copy(
  const hexapod_interfaces__msg__MotorCommandArray * input,
  hexapod_interfaces__msg__MotorCommandArray * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // commands
  if (!hexapod_interfaces__msg__MotorCommand__Sequence__copy(
      &(input->commands), &(output->commands)))
  {
    return false;
  }
  return true;
}

hexapod_interfaces__msg__MotorCommandArray *
hexapod_interfaces__msg__MotorCommandArray__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  hexapod_interfaces__msg__MotorCommandArray * msg = (hexapod_interfaces__msg__MotorCommandArray *)allocator.allocate(sizeof(hexapod_interfaces__msg__MotorCommandArray), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(hexapod_interfaces__msg__MotorCommandArray));
  bool success = hexapod_interfaces__msg__MotorCommandArray__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
hexapod_interfaces__msg__MotorCommandArray__destroy(hexapod_interfaces__msg__MotorCommandArray * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    hexapod_interfaces__msg__MotorCommandArray__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
hexapod_interfaces__msg__MotorCommandArray__Sequence__init(hexapod_interfaces__msg__MotorCommandArray__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  hexapod_interfaces__msg__MotorCommandArray * data = NULL;

  if (size) {
    data = (hexapod_interfaces__msg__MotorCommandArray *)allocator.zero_allocate(size, sizeof(hexapod_interfaces__msg__MotorCommandArray), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = hexapod_interfaces__msg__MotorCommandArray__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        hexapod_interfaces__msg__MotorCommandArray__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
hexapod_interfaces__msg__MotorCommandArray__Sequence__fini(hexapod_interfaces__msg__MotorCommandArray__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      hexapod_interfaces__msg__MotorCommandArray__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

hexapod_interfaces__msg__MotorCommandArray__Sequence *
hexapod_interfaces__msg__MotorCommandArray__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  hexapod_interfaces__msg__MotorCommandArray__Sequence * array = (hexapod_interfaces__msg__MotorCommandArray__Sequence *)allocator.allocate(sizeof(hexapod_interfaces__msg__MotorCommandArray__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = hexapod_interfaces__msg__MotorCommandArray__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
hexapod_interfaces__msg__MotorCommandArray__Sequence__destroy(hexapod_interfaces__msg__MotorCommandArray__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    hexapod_interfaces__msg__MotorCommandArray__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
hexapod_interfaces__msg__MotorCommandArray__Sequence__are_equal(const hexapod_interfaces__msg__MotorCommandArray__Sequence * lhs, const hexapod_interfaces__msg__MotorCommandArray__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!hexapod_interfaces__msg__MotorCommandArray__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
hexapod_interfaces__msg__MotorCommandArray__Sequence__copy(
  const hexapod_interfaces__msg__MotorCommandArray__Sequence * input,
  hexapod_interfaces__msg__MotorCommandArray__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(hexapod_interfaces__msg__MotorCommandArray);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    hexapod_interfaces__msg__MotorCommandArray * data =
      (hexapod_interfaces__msg__MotorCommandArray *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!hexapod_interfaces__msg__MotorCommandArray__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          hexapod_interfaces__msg__MotorCommandArray__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!hexapod_interfaces__msg__MotorCommandArray__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
