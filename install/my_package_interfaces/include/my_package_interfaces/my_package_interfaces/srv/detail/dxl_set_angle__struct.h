// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from my_package_interfaces:srv/DxlSetAngle.idl
// generated code does not contain a copyright notice

#ifndef MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__STRUCT_H_
#define MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in srv/DxlSetAngle in the package my_package_interfaces.
typedef struct my_package_interfaces__srv__DxlSetAngle_Request
{
  double angle_deg;
} my_package_interfaces__srv__DxlSetAngle_Request;

// Struct for a sequence of my_package_interfaces__srv__DxlSetAngle_Request.
typedef struct my_package_interfaces__srv__DxlSetAngle_Request__Sequence
{
  my_package_interfaces__srv__DxlSetAngle_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} my_package_interfaces__srv__DxlSetAngle_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'message'
#include "rosidl_runtime_c/string.h"

/// Struct defined in srv/DxlSetAngle in the package my_package_interfaces.
typedef struct my_package_interfaces__srv__DxlSetAngle_Response
{
  bool success;
  rosidl_runtime_c__String message;
} my_package_interfaces__srv__DxlSetAngle_Response;

// Struct for a sequence of my_package_interfaces__srv__DxlSetAngle_Response.
typedef struct my_package_interfaces__srv__DxlSetAngle_Response__Sequence
{
  my_package_interfaces__srv__DxlSetAngle_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} my_package_interfaces__srv__DxlSetAngle_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__STRUCT_H_
