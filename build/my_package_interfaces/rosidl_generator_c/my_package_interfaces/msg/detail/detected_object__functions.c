// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from my_package_interfaces:msg/DetectedObject.idl
// generated code does not contain a copyright notice
#include "my_package_interfaces/msg/detail/detected_object__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `object_id`
// Member `class_name`
// Member `support_object_id`
#include "rosidl_runtime_c/string_functions.h"

bool
my_package_interfaces__msg__DetectedObject__init(my_package_interfaces__msg__DetectedObject * msg)
{
  if (!msg) {
    return false;
  }
  // object_id
  if (!rosidl_runtime_c__String__init(&msg->object_id)) {
    my_package_interfaces__msg__DetectedObject__fini(msg);
    return false;
  }
  // class_name
  if (!rosidl_runtime_c__String__init(&msg->class_name)) {
    my_package_interfaces__msg__DetectedObject__fini(msg);
    return false;
  }
  // x
  // y
  // z
  // radius
  // width
  // height
  // depth
  // confidence
  // tracking_id
  // stack_level
  // support_object_id
  if (!rosidl_runtime_c__String__init(&msg->support_object_id)) {
    my_package_interfaces__msg__DetectedObject__fini(msg);
    return false;
  }
  // occlusion_prob
  // grasp_score
  // is_target
  return true;
}

void
my_package_interfaces__msg__DetectedObject__fini(my_package_interfaces__msg__DetectedObject * msg)
{
  if (!msg) {
    return;
  }
  // object_id
  rosidl_runtime_c__String__fini(&msg->object_id);
  // class_name
  rosidl_runtime_c__String__fini(&msg->class_name);
  // x
  // y
  // z
  // radius
  // width
  // height
  // depth
  // confidence
  // tracking_id
  // stack_level
  // support_object_id
  rosidl_runtime_c__String__fini(&msg->support_object_id);
  // occlusion_prob
  // grasp_score
  // is_target
}

bool
my_package_interfaces__msg__DetectedObject__are_equal(const my_package_interfaces__msg__DetectedObject * lhs, const my_package_interfaces__msg__DetectedObject * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // object_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->object_id), &(rhs->object_id)))
  {
    return false;
  }
  // class_name
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->class_name), &(rhs->class_name)))
  {
    return false;
  }
  // x
  if (lhs->x != rhs->x) {
    return false;
  }
  // y
  if (lhs->y != rhs->y) {
    return false;
  }
  // z
  if (lhs->z != rhs->z) {
    return false;
  }
  // radius
  if (lhs->radius != rhs->radius) {
    return false;
  }
  // width
  if (lhs->width != rhs->width) {
    return false;
  }
  // height
  if (lhs->height != rhs->height) {
    return false;
  }
  // depth
  if (lhs->depth != rhs->depth) {
    return false;
  }
  // confidence
  if (lhs->confidence != rhs->confidence) {
    return false;
  }
  // tracking_id
  if (lhs->tracking_id != rhs->tracking_id) {
    return false;
  }
  // stack_level
  if (lhs->stack_level != rhs->stack_level) {
    return false;
  }
  // support_object_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->support_object_id), &(rhs->support_object_id)))
  {
    return false;
  }
  // occlusion_prob
  if (lhs->occlusion_prob != rhs->occlusion_prob) {
    return false;
  }
  // grasp_score
  if (lhs->grasp_score != rhs->grasp_score) {
    return false;
  }
  // is_target
  if (lhs->is_target != rhs->is_target) {
    return false;
  }
  return true;
}

bool
my_package_interfaces__msg__DetectedObject__copy(
  const my_package_interfaces__msg__DetectedObject * input,
  my_package_interfaces__msg__DetectedObject * output)
{
  if (!input || !output) {
    return false;
  }
  // object_id
  if (!rosidl_runtime_c__String__copy(
      &(input->object_id), &(output->object_id)))
  {
    return false;
  }
  // class_name
  if (!rosidl_runtime_c__String__copy(
      &(input->class_name), &(output->class_name)))
  {
    return false;
  }
  // x
  output->x = input->x;
  // y
  output->y = input->y;
  // z
  output->z = input->z;
  // radius
  output->radius = input->radius;
  // width
  output->width = input->width;
  // height
  output->height = input->height;
  // depth
  output->depth = input->depth;
  // confidence
  output->confidence = input->confidence;
  // tracking_id
  output->tracking_id = input->tracking_id;
  // stack_level
  output->stack_level = input->stack_level;
  // support_object_id
  if (!rosidl_runtime_c__String__copy(
      &(input->support_object_id), &(output->support_object_id)))
  {
    return false;
  }
  // occlusion_prob
  output->occlusion_prob = input->occlusion_prob;
  // grasp_score
  output->grasp_score = input->grasp_score;
  // is_target
  output->is_target = input->is_target;
  return true;
}

my_package_interfaces__msg__DetectedObject *
my_package_interfaces__msg__DetectedObject__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  my_package_interfaces__msg__DetectedObject * msg = (my_package_interfaces__msg__DetectedObject *)allocator.allocate(sizeof(my_package_interfaces__msg__DetectedObject), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(my_package_interfaces__msg__DetectedObject));
  bool success = my_package_interfaces__msg__DetectedObject__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
my_package_interfaces__msg__DetectedObject__destroy(my_package_interfaces__msg__DetectedObject * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    my_package_interfaces__msg__DetectedObject__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
my_package_interfaces__msg__DetectedObject__Sequence__init(my_package_interfaces__msg__DetectedObject__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  my_package_interfaces__msg__DetectedObject * data = NULL;

  if (size) {
    data = (my_package_interfaces__msg__DetectedObject *)allocator.zero_allocate(size, sizeof(my_package_interfaces__msg__DetectedObject), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = my_package_interfaces__msg__DetectedObject__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        my_package_interfaces__msg__DetectedObject__fini(&data[i - 1]);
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
my_package_interfaces__msg__DetectedObject__Sequence__fini(my_package_interfaces__msg__DetectedObject__Sequence * array)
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
      my_package_interfaces__msg__DetectedObject__fini(&array->data[i]);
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

my_package_interfaces__msg__DetectedObject__Sequence *
my_package_interfaces__msg__DetectedObject__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  my_package_interfaces__msg__DetectedObject__Sequence * array = (my_package_interfaces__msg__DetectedObject__Sequence *)allocator.allocate(sizeof(my_package_interfaces__msg__DetectedObject__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = my_package_interfaces__msg__DetectedObject__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
my_package_interfaces__msg__DetectedObject__Sequence__destroy(my_package_interfaces__msg__DetectedObject__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    my_package_interfaces__msg__DetectedObject__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
my_package_interfaces__msg__DetectedObject__Sequence__are_equal(const my_package_interfaces__msg__DetectedObject__Sequence * lhs, const my_package_interfaces__msg__DetectedObject__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!my_package_interfaces__msg__DetectedObject__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
my_package_interfaces__msg__DetectedObject__Sequence__copy(
  const my_package_interfaces__msg__DetectedObject__Sequence * input,
  my_package_interfaces__msg__DetectedObject__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(my_package_interfaces__msg__DetectedObject);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    my_package_interfaces__msg__DetectedObject * data =
      (my_package_interfaces__msg__DetectedObject *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!my_package_interfaces__msg__DetectedObject__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          my_package_interfaces__msg__DetectedObject__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!my_package_interfaces__msg__DetectedObject__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
