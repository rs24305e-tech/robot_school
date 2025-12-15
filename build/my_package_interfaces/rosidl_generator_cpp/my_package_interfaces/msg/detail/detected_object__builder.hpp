// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from my_package_interfaces:msg/DetectedObject.idl
// generated code does not contain a copyright notice

#ifndef MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__BUILDER_HPP_
#define MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "my_package_interfaces/msg/detail/detected_object__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace my_package_interfaces
{

namespace msg
{

namespace builder
{

class Init_DetectedObject_is_target
{
public:
  explicit Init_DetectedObject_is_target(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  ::my_package_interfaces::msg::DetectedObject is_target(::my_package_interfaces::msg::DetectedObject::_is_target_type arg)
  {
    msg_.is_target = std::move(arg);
    return std::move(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_grasp_score
{
public:
  explicit Init_DetectedObject_grasp_score(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_is_target grasp_score(::my_package_interfaces::msg::DetectedObject::_grasp_score_type arg)
  {
    msg_.grasp_score = std::move(arg);
    return Init_DetectedObject_is_target(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_occlusion_prob
{
public:
  explicit Init_DetectedObject_occlusion_prob(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_grasp_score occlusion_prob(::my_package_interfaces::msg::DetectedObject::_occlusion_prob_type arg)
  {
    msg_.occlusion_prob = std::move(arg);
    return Init_DetectedObject_grasp_score(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_support_object_id
{
public:
  explicit Init_DetectedObject_support_object_id(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_occlusion_prob support_object_id(::my_package_interfaces::msg::DetectedObject::_support_object_id_type arg)
  {
    msg_.support_object_id = std::move(arg);
    return Init_DetectedObject_occlusion_prob(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_stack_level
{
public:
  explicit Init_DetectedObject_stack_level(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_support_object_id stack_level(::my_package_interfaces::msg::DetectedObject::_stack_level_type arg)
  {
    msg_.stack_level = std::move(arg);
    return Init_DetectedObject_support_object_id(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_tracking_id
{
public:
  explicit Init_DetectedObject_tracking_id(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_stack_level tracking_id(::my_package_interfaces::msg::DetectedObject::_tracking_id_type arg)
  {
    msg_.tracking_id = std::move(arg);
    return Init_DetectedObject_stack_level(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_confidence
{
public:
  explicit Init_DetectedObject_confidence(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_tracking_id confidence(::my_package_interfaces::msg::DetectedObject::_confidence_type arg)
  {
    msg_.confidence = std::move(arg);
    return Init_DetectedObject_tracking_id(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_depth
{
public:
  explicit Init_DetectedObject_depth(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_confidence depth(::my_package_interfaces::msg::DetectedObject::_depth_type arg)
  {
    msg_.depth = std::move(arg);
    return Init_DetectedObject_confidence(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_height
{
public:
  explicit Init_DetectedObject_height(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_depth height(::my_package_interfaces::msg::DetectedObject::_height_type arg)
  {
    msg_.height = std::move(arg);
    return Init_DetectedObject_depth(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_width
{
public:
  explicit Init_DetectedObject_width(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_height width(::my_package_interfaces::msg::DetectedObject::_width_type arg)
  {
    msg_.width = std::move(arg);
    return Init_DetectedObject_height(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_radius
{
public:
  explicit Init_DetectedObject_radius(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_width radius(::my_package_interfaces::msg::DetectedObject::_radius_type arg)
  {
    msg_.radius = std::move(arg);
    return Init_DetectedObject_width(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_z
{
public:
  explicit Init_DetectedObject_z(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_radius z(::my_package_interfaces::msg::DetectedObject::_z_type arg)
  {
    msg_.z = std::move(arg);
    return Init_DetectedObject_radius(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_y
{
public:
  explicit Init_DetectedObject_y(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_z y(::my_package_interfaces::msg::DetectedObject::_y_type arg)
  {
    msg_.y = std::move(arg);
    return Init_DetectedObject_z(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_x
{
public:
  explicit Init_DetectedObject_x(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_y x(::my_package_interfaces::msg::DetectedObject::_x_type arg)
  {
    msg_.x = std::move(arg);
    return Init_DetectedObject_y(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_class_name
{
public:
  explicit Init_DetectedObject_class_name(::my_package_interfaces::msg::DetectedObject & msg)
  : msg_(msg)
  {}
  Init_DetectedObject_x class_name(::my_package_interfaces::msg::DetectedObject::_class_name_type arg)
  {
    msg_.class_name = std::move(arg);
    return Init_DetectedObject_x(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

class Init_DetectedObject_object_id
{
public:
  Init_DetectedObject_object_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_DetectedObject_class_name object_id(::my_package_interfaces::msg::DetectedObject::_object_id_type arg)
  {
    msg_.object_id = std::move(arg);
    return Init_DetectedObject_class_name(msg_);
  }

private:
  ::my_package_interfaces::msg::DetectedObject msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::my_package_interfaces::msg::DetectedObject>()
{
  return my_package_interfaces::msg::builder::Init_DetectedObject_object_id();
}

}  // namespace my_package_interfaces

#endif  // MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__BUILDER_HPP_
