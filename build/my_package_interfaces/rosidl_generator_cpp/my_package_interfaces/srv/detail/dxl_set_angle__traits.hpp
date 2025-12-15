// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from my_package_interfaces:srv/DxlSetAngle.idl
// generated code does not contain a copyright notice

#ifndef MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__TRAITS_HPP_
#define MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "my_package_interfaces/srv/detail/dxl_set_angle__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace my_package_interfaces
{

namespace srv
{

inline void to_flow_style_yaml(
  const DxlSetAngle_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: angle_deg
  {
    out << "angle_deg: ";
    rosidl_generator_traits::value_to_yaml(msg.angle_deg, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const DxlSetAngle_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: angle_deg
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "angle_deg: ";
    rosidl_generator_traits::value_to_yaml(msg.angle_deg, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const DxlSetAngle_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace my_package_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use my_package_interfaces::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const my_package_interfaces::srv::DxlSetAngle_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  my_package_interfaces::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use my_package_interfaces::srv::to_yaml() instead")]]
inline std::string to_yaml(const my_package_interfaces::srv::DxlSetAngle_Request & msg)
{
  return my_package_interfaces::srv::to_yaml(msg);
}

template<>
inline const char * data_type<my_package_interfaces::srv::DxlSetAngle_Request>()
{
  return "my_package_interfaces::srv::DxlSetAngle_Request";
}

template<>
inline const char * name<my_package_interfaces::srv::DxlSetAngle_Request>()
{
  return "my_package_interfaces/srv/DxlSetAngle_Request";
}

template<>
struct has_fixed_size<my_package_interfaces::srv::DxlSetAngle_Request>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<my_package_interfaces::srv::DxlSetAngle_Request>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<my_package_interfaces::srv::DxlSetAngle_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace my_package_interfaces
{

namespace srv
{

inline void to_flow_style_yaml(
  const DxlSetAngle_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: success
  {
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
    out << ", ";
  }

  // member: message
  {
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const DxlSetAngle_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: success
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
    out << "\n";
  }

  // member: message
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const DxlSetAngle_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace my_package_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use my_package_interfaces::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const my_package_interfaces::srv::DxlSetAngle_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  my_package_interfaces::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use my_package_interfaces::srv::to_yaml() instead")]]
inline std::string to_yaml(const my_package_interfaces::srv::DxlSetAngle_Response & msg)
{
  return my_package_interfaces::srv::to_yaml(msg);
}

template<>
inline const char * data_type<my_package_interfaces::srv::DxlSetAngle_Response>()
{
  return "my_package_interfaces::srv::DxlSetAngle_Response";
}

template<>
inline const char * name<my_package_interfaces::srv::DxlSetAngle_Response>()
{
  return "my_package_interfaces/srv/DxlSetAngle_Response";
}

template<>
struct has_fixed_size<my_package_interfaces::srv::DxlSetAngle_Response>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<my_package_interfaces::srv::DxlSetAngle_Response>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<my_package_interfaces::srv::DxlSetAngle_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<my_package_interfaces::srv::DxlSetAngle>()
{
  return "my_package_interfaces::srv::DxlSetAngle";
}

template<>
inline const char * name<my_package_interfaces::srv::DxlSetAngle>()
{
  return "my_package_interfaces/srv/DxlSetAngle";
}

template<>
struct has_fixed_size<my_package_interfaces::srv::DxlSetAngle>
  : std::integral_constant<
    bool,
    has_fixed_size<my_package_interfaces::srv::DxlSetAngle_Request>::value &&
    has_fixed_size<my_package_interfaces::srv::DxlSetAngle_Response>::value
  >
{
};

template<>
struct has_bounded_size<my_package_interfaces::srv::DxlSetAngle>
  : std::integral_constant<
    bool,
    has_bounded_size<my_package_interfaces::srv::DxlSetAngle_Request>::value &&
    has_bounded_size<my_package_interfaces::srv::DxlSetAngle_Response>::value
  >
{
};

template<>
struct is_service<my_package_interfaces::srv::DxlSetAngle>
  : std::true_type
{
};

template<>
struct is_service_request<my_package_interfaces::srv::DxlSetAngle_Request>
  : std::true_type
{
};

template<>
struct is_service_response<my_package_interfaces::srv::DxlSetAngle_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__TRAITS_HPP_
