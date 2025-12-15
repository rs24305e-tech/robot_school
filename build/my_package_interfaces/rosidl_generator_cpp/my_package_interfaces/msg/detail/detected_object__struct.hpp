// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from my_package_interfaces:msg/DetectedObject.idl
// generated code does not contain a copyright notice

#ifndef MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__STRUCT_HPP_
#define MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__my_package_interfaces__msg__DetectedObject __attribute__((deprecated))
#else
# define DEPRECATED__my_package_interfaces__msg__DetectedObject __declspec(deprecated)
#endif

namespace my_package_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct DetectedObject_
{
  using Type = DetectedObject_<ContainerAllocator>;

  explicit DetectedObject_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->object_id = "";
      this->class_name = "";
      this->x = 0.0f;
      this->y = 0.0f;
      this->z = 0.0f;
      this->radius = 0.0f;
      this->width = 0.0f;
      this->height = 0.0f;
      this->depth = 0.0f;
      this->confidence = 0.0f;
      this->tracking_id = 0l;
      this->stack_level = 0l;
      this->support_object_id = "";
      this->occlusion_prob = 0.0f;
      this->grasp_score = 0.0f;
      this->is_target = false;
    }
  }

  explicit DetectedObject_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : object_id(_alloc),
    class_name(_alloc),
    support_object_id(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->object_id = "";
      this->class_name = "";
      this->x = 0.0f;
      this->y = 0.0f;
      this->z = 0.0f;
      this->radius = 0.0f;
      this->width = 0.0f;
      this->height = 0.0f;
      this->depth = 0.0f;
      this->confidence = 0.0f;
      this->tracking_id = 0l;
      this->stack_level = 0l;
      this->support_object_id = "";
      this->occlusion_prob = 0.0f;
      this->grasp_score = 0.0f;
      this->is_target = false;
    }
  }

  // field types and members
  using _object_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _object_id_type object_id;
  using _class_name_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _class_name_type class_name;
  using _x_type =
    float;
  _x_type x;
  using _y_type =
    float;
  _y_type y;
  using _z_type =
    float;
  _z_type z;
  using _radius_type =
    float;
  _radius_type radius;
  using _width_type =
    float;
  _width_type width;
  using _height_type =
    float;
  _height_type height;
  using _depth_type =
    float;
  _depth_type depth;
  using _confidence_type =
    float;
  _confidence_type confidence;
  using _tracking_id_type =
    int32_t;
  _tracking_id_type tracking_id;
  using _stack_level_type =
    int32_t;
  _stack_level_type stack_level;
  using _support_object_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _support_object_id_type support_object_id;
  using _occlusion_prob_type =
    float;
  _occlusion_prob_type occlusion_prob;
  using _grasp_score_type =
    float;
  _grasp_score_type grasp_score;
  using _is_target_type =
    bool;
  _is_target_type is_target;

  // setters for named parameter idiom
  Type & set__object_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->object_id = _arg;
    return *this;
  }
  Type & set__class_name(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->class_name = _arg;
    return *this;
  }
  Type & set__x(
    const float & _arg)
  {
    this->x = _arg;
    return *this;
  }
  Type & set__y(
    const float & _arg)
  {
    this->y = _arg;
    return *this;
  }
  Type & set__z(
    const float & _arg)
  {
    this->z = _arg;
    return *this;
  }
  Type & set__radius(
    const float & _arg)
  {
    this->radius = _arg;
    return *this;
  }
  Type & set__width(
    const float & _arg)
  {
    this->width = _arg;
    return *this;
  }
  Type & set__height(
    const float & _arg)
  {
    this->height = _arg;
    return *this;
  }
  Type & set__depth(
    const float & _arg)
  {
    this->depth = _arg;
    return *this;
  }
  Type & set__confidence(
    const float & _arg)
  {
    this->confidence = _arg;
    return *this;
  }
  Type & set__tracking_id(
    const int32_t & _arg)
  {
    this->tracking_id = _arg;
    return *this;
  }
  Type & set__stack_level(
    const int32_t & _arg)
  {
    this->stack_level = _arg;
    return *this;
  }
  Type & set__support_object_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->support_object_id = _arg;
    return *this;
  }
  Type & set__occlusion_prob(
    const float & _arg)
  {
    this->occlusion_prob = _arg;
    return *this;
  }
  Type & set__grasp_score(
    const float & _arg)
  {
    this->grasp_score = _arg;
    return *this;
  }
  Type & set__is_target(
    const bool & _arg)
  {
    this->is_target = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    my_package_interfaces::msg::DetectedObject_<ContainerAllocator> *;
  using ConstRawPtr =
    const my_package_interfaces::msg::DetectedObject_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<my_package_interfaces::msg::DetectedObject_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<my_package_interfaces::msg::DetectedObject_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      my_package_interfaces::msg::DetectedObject_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<my_package_interfaces::msg::DetectedObject_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      my_package_interfaces::msg::DetectedObject_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<my_package_interfaces::msg::DetectedObject_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<my_package_interfaces::msg::DetectedObject_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<my_package_interfaces::msg::DetectedObject_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__my_package_interfaces__msg__DetectedObject
    std::shared_ptr<my_package_interfaces::msg::DetectedObject_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__my_package_interfaces__msg__DetectedObject
    std::shared_ptr<my_package_interfaces::msg::DetectedObject_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const DetectedObject_ & other) const
  {
    if (this->object_id != other.object_id) {
      return false;
    }
    if (this->class_name != other.class_name) {
      return false;
    }
    if (this->x != other.x) {
      return false;
    }
    if (this->y != other.y) {
      return false;
    }
    if (this->z != other.z) {
      return false;
    }
    if (this->radius != other.radius) {
      return false;
    }
    if (this->width != other.width) {
      return false;
    }
    if (this->height != other.height) {
      return false;
    }
    if (this->depth != other.depth) {
      return false;
    }
    if (this->confidence != other.confidence) {
      return false;
    }
    if (this->tracking_id != other.tracking_id) {
      return false;
    }
    if (this->stack_level != other.stack_level) {
      return false;
    }
    if (this->support_object_id != other.support_object_id) {
      return false;
    }
    if (this->occlusion_prob != other.occlusion_prob) {
      return false;
    }
    if (this->grasp_score != other.grasp_score) {
      return false;
    }
    if (this->is_target != other.is_target) {
      return false;
    }
    return true;
  }
  bool operator!=(const DetectedObject_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct DetectedObject_

// alias to use template instance with default allocator
using DetectedObject =
  my_package_interfaces::msg::DetectedObject_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace my_package_interfaces

#endif  // MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__STRUCT_HPP_
