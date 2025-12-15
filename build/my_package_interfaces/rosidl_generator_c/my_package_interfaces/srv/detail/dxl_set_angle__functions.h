// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from my_package_interfaces:srv/DxlSetAngle.idl
// generated code does not contain a copyright notice

#ifndef MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__FUNCTIONS_H_
#define MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "my_package_interfaces/msg/rosidl_generator_c__visibility_control.h"

#include "my_package_interfaces/srv/detail/dxl_set_angle__struct.h"

/// Initialize srv/DxlSetAngle message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * my_package_interfaces__srv__DxlSetAngle_Request
 * )) before or use
 * my_package_interfaces__srv__DxlSetAngle_Request__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Request__init(my_package_interfaces__srv__DxlSetAngle_Request * msg);

/// Finalize srv/DxlSetAngle message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
void
my_package_interfaces__srv__DxlSetAngle_Request__fini(my_package_interfaces__srv__DxlSetAngle_Request * msg);

/// Create srv/DxlSetAngle message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * my_package_interfaces__srv__DxlSetAngle_Request__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
my_package_interfaces__srv__DxlSetAngle_Request *
my_package_interfaces__srv__DxlSetAngle_Request__create();

/// Destroy srv/DxlSetAngle message.
/**
 * It calls
 * my_package_interfaces__srv__DxlSetAngle_Request__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
void
my_package_interfaces__srv__DxlSetAngle_Request__destroy(my_package_interfaces__srv__DxlSetAngle_Request * msg);

/// Check for srv/DxlSetAngle message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Request__are_equal(const my_package_interfaces__srv__DxlSetAngle_Request * lhs, const my_package_interfaces__srv__DxlSetAngle_Request * rhs);

/// Copy a srv/DxlSetAngle message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Request__copy(
  const my_package_interfaces__srv__DxlSetAngle_Request * input,
  my_package_interfaces__srv__DxlSetAngle_Request * output);

/// Initialize array of srv/DxlSetAngle messages.
/**
 * It allocates the memory for the number of elements and calls
 * my_package_interfaces__srv__DxlSetAngle_Request__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Request__Sequence__init(my_package_interfaces__srv__DxlSetAngle_Request__Sequence * array, size_t size);

/// Finalize array of srv/DxlSetAngle messages.
/**
 * It calls
 * my_package_interfaces__srv__DxlSetAngle_Request__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
void
my_package_interfaces__srv__DxlSetAngle_Request__Sequence__fini(my_package_interfaces__srv__DxlSetAngle_Request__Sequence * array);

/// Create array of srv/DxlSetAngle messages.
/**
 * It allocates the memory for the array and calls
 * my_package_interfaces__srv__DxlSetAngle_Request__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
my_package_interfaces__srv__DxlSetAngle_Request__Sequence *
my_package_interfaces__srv__DxlSetAngle_Request__Sequence__create(size_t size);

/// Destroy array of srv/DxlSetAngle messages.
/**
 * It calls
 * my_package_interfaces__srv__DxlSetAngle_Request__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
void
my_package_interfaces__srv__DxlSetAngle_Request__Sequence__destroy(my_package_interfaces__srv__DxlSetAngle_Request__Sequence * array);

/// Check for srv/DxlSetAngle message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Request__Sequence__are_equal(const my_package_interfaces__srv__DxlSetAngle_Request__Sequence * lhs, const my_package_interfaces__srv__DxlSetAngle_Request__Sequence * rhs);

/// Copy an array of srv/DxlSetAngle messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Request__Sequence__copy(
  const my_package_interfaces__srv__DxlSetAngle_Request__Sequence * input,
  my_package_interfaces__srv__DxlSetAngle_Request__Sequence * output);

/// Initialize srv/DxlSetAngle message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * my_package_interfaces__srv__DxlSetAngle_Response
 * )) before or use
 * my_package_interfaces__srv__DxlSetAngle_Response__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Response__init(my_package_interfaces__srv__DxlSetAngle_Response * msg);

/// Finalize srv/DxlSetAngle message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
void
my_package_interfaces__srv__DxlSetAngle_Response__fini(my_package_interfaces__srv__DxlSetAngle_Response * msg);

/// Create srv/DxlSetAngle message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * my_package_interfaces__srv__DxlSetAngle_Response__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
my_package_interfaces__srv__DxlSetAngle_Response *
my_package_interfaces__srv__DxlSetAngle_Response__create();

/// Destroy srv/DxlSetAngle message.
/**
 * It calls
 * my_package_interfaces__srv__DxlSetAngle_Response__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
void
my_package_interfaces__srv__DxlSetAngle_Response__destroy(my_package_interfaces__srv__DxlSetAngle_Response * msg);

/// Check for srv/DxlSetAngle message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Response__are_equal(const my_package_interfaces__srv__DxlSetAngle_Response * lhs, const my_package_interfaces__srv__DxlSetAngle_Response * rhs);

/// Copy a srv/DxlSetAngle message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Response__copy(
  const my_package_interfaces__srv__DxlSetAngle_Response * input,
  my_package_interfaces__srv__DxlSetAngle_Response * output);

/// Initialize array of srv/DxlSetAngle messages.
/**
 * It allocates the memory for the number of elements and calls
 * my_package_interfaces__srv__DxlSetAngle_Response__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Response__Sequence__init(my_package_interfaces__srv__DxlSetAngle_Response__Sequence * array, size_t size);

/// Finalize array of srv/DxlSetAngle messages.
/**
 * It calls
 * my_package_interfaces__srv__DxlSetAngle_Response__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
void
my_package_interfaces__srv__DxlSetAngle_Response__Sequence__fini(my_package_interfaces__srv__DxlSetAngle_Response__Sequence * array);

/// Create array of srv/DxlSetAngle messages.
/**
 * It allocates the memory for the array and calls
 * my_package_interfaces__srv__DxlSetAngle_Response__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
my_package_interfaces__srv__DxlSetAngle_Response__Sequence *
my_package_interfaces__srv__DxlSetAngle_Response__Sequence__create(size_t size);

/// Destroy array of srv/DxlSetAngle messages.
/**
 * It calls
 * my_package_interfaces__srv__DxlSetAngle_Response__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
void
my_package_interfaces__srv__DxlSetAngle_Response__Sequence__destroy(my_package_interfaces__srv__DxlSetAngle_Response__Sequence * array);

/// Check for srv/DxlSetAngle message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Response__Sequence__are_equal(const my_package_interfaces__srv__DxlSetAngle_Response__Sequence * lhs, const my_package_interfaces__srv__DxlSetAngle_Response__Sequence * rhs);

/// Copy an array of srv/DxlSetAngle messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_my_package_interfaces
bool
my_package_interfaces__srv__DxlSetAngle_Response__Sequence__copy(
  const my_package_interfaces__srv__DxlSetAngle_Response__Sequence * input,
  my_package_interfaces__srv__DxlSetAngle_Response__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__FUNCTIONS_H_
