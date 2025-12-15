// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from my_package_interfaces:msg/DetectedObject.idl
// generated code does not contain a copyright notice

#ifndef MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__TRAITS_HPP_
#define MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "my_package_interfaces/msg/detail/detected_object__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace my_package_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const DetectedObject & msg,
  std::ostream & out)
{
  out << "{";
  // member: object_id
  {
    out << "object_id: ";
    rosidl_generator_traits::value_to_yaml(msg.object_id, out);
    out << ", ";
  }

  // member: class_name
  {
    out << "class_name: ";
    rosidl_generator_traits::value_to_yaml(msg.class_name, out);
    out << ", ";
  }

  // member: x
  {
    out << "x: ";
    rosidl_generator_traits::value_to_yaml(msg.x, out);
    out << ", ";
  }

  // member: y
  {
    out << "y: ";
    rosidl_generator_traits::value_to_yaml(msg.y, out);
    out << ", ";
  }

  // member: z
  {
    out << "z: ";
    rosidl_generator_traits::value_to_yaml(msg.z, out);
    out << ", ";
  }

  // member: radius
  {
    out << "radius: ";
    rosidl_generator_traits::value_to_yaml(msg.radius, out);
    out << ", ";
  }

  // member: width
  {
    out << "width: ";
    rosidl_generator_traits::value_to_yaml(msg.width, out);
    out << ", ";
  }

  // member: height
  {
    out << "height: ";
    rosidl_generator_traits::value_to_yaml(msg.height, out);
    out << ", ";
  }

  // member: depth
  {
    out << "depth: ";
    rosidl_generator_traits::value_to_yaml(msg.depth, out);
    out << ", ";
  }

  // member: confidence
  {
    out << "confidence: ";
    rosidl_generator_traits::value_to_yaml(msg.confidence, out);
    out << ", ";
  }

  // member: tracking_id
  {
    out << "tracking_id: ";
    rosidl_generator_traits::value_to_yaml(msg.tracking_id, out);
    out << ", ";
  }

  // member: stack_level
  {
    out << "stack_level: ";
    rosidl_generator_traits::value_to_yaml(msg.stack_level, out);
    out << ", ";
  }

  // member: support_object_id
  {
    out << "support_object_id: ";
    rosidl_generator_traits::value_to_yaml(msg.support_object_id, out);
    out << ", ";
  }

  // member: occlusion_prob
  {
    out << "occlusion_prob: ";
    rosidl_generator_traits::value_to_yaml(msg.occlusion_prob, out);
    out << ", ";
  }

  // member: grasp_score
  {
    out << "grasp_score: ";
    rosidl_generator_traits::value_to_yaml(msg.grasp_score, out);
    out << ", ";
  }

  // member: is_target
  {
    out << "is_target: ";
    rosidl_generator_traits::value_to_yaml(msg.is_target, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const DetectedObject & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: object_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "object_id: ";
    rosidl_generator_traits::value_to_yaml(msg.object_id, out);
    out << "\n";
  }

  // member: class_name
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "class_name: ";
    rosidl_generator_traits::value_to_yaml(msg.class_name, out);
    out << "\n";
  }

  // member: x
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "x: ";
    rosidl_generator_traits::value_to_yaml(msg.x, out);
    out << "\n";
  }

  // member: y
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "y: ";
    rosidl_generator_traits::value_to_yaml(msg.y, out);
    out << "\n";
  }

  // member: z
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "z: ";
    rosidl_generator_traits::value_to_yaml(msg.z, out);
    out << "\n";
  }

  // member: radius
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "radius: ";
    rosidl_generator_traits::value_to_yaml(msg.radius, out);
    out << "\n";
  }

  // member: width
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "width: ";
    rosidl_generator_traits::value_to_yaml(msg.width, out);
    out << "\n";
  }

  // member: height
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "height: ";
    rosidl_generator_traits::value_to_yaml(msg.height, out);
    out << "\n";
  }

  // member: depth
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "depth: ";
    rosidl_generator_traits::value_to_yaml(msg.depth, out);
    out << "\n";
  }

  // member: confidence
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "confidence: ";
    rosidl_generator_traits::value_to_yaml(msg.confidence, out);
    out << "\n";
  }

  // member: tracking_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "tracking_id: ";
    rosidl_generator_traits::value_to_yaml(msg.tracking_id, out);
    out << "\n";
  }

  // member: stack_level
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "stack_level: ";
    rosidl_generator_traits::value_to_yaml(msg.stack_level, out);
    out << "\n";
  }

  // member: support_object_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "support_object_id: ";
    rosidl_generator_traits::value_to_yaml(msg.support_object_id, out);
    out << "\n";
  }

  // member: occlusion_prob
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "occlusion_prob: ";
    rosidl_generator_traits::value_to_yaml(msg.occlusion_prob, out);
    out << "\n";
  }

  // member: grasp_score
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "grasp_score: ";
    rosidl_generator_traits::value_to_yaml(msg.grasp_score, out);
    out << "\n";
  }

  // member: is_target
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "is_target: ";
    rosidl_generator_traits::value_to_yaml(msg.is_target, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const DetectedObject & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace my_package_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use my_package_interfaces::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const my_package_interfaces::msg::DetectedObject & msg,
  std::ostream & out, size_t indentation = 0)
{
  my_package_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use my_package_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const my_package_interfaces::msg::DetectedObject & msg)
{
  return my_package_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<my_package_interfaces::msg::DetectedObject>()
{
  return "my_package_interfaces::msg::DetectedObject";
}

template<>
inline const char * name<my_package_interfaces::msg::DetectedObject>()
{
  return "my_package_interfaces/msg/DetectedObject";
}

template<>
struct has_fixed_size<my_package_interfaces::msg::DetectedObject>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<my_package_interfaces::msg::DetectedObject>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<my_package_interfaces::msg::DetectedObject>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__TRAITS_HPP_
