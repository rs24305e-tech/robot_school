// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from my_package_interfaces:srv/DxlSetAngle.idl
// generated code does not contain a copyright notice

#ifndef MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__STRUCT_HPP_
#define MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__my_package_interfaces__srv__DxlSetAngle_Request __attribute__((deprecated))
#else
# define DEPRECATED__my_package_interfaces__srv__DxlSetAngle_Request __declspec(deprecated)
#endif

namespace my_package_interfaces
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct DxlSetAngle_Request_
{
  using Type = DxlSetAngle_Request_<ContainerAllocator>;

  explicit DxlSetAngle_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->angle_deg = 0.0;
    }
  }

  explicit DxlSetAngle_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->angle_deg = 0.0;
    }
  }

  // field types and members
  using _angle_deg_type =
    double;
  _angle_deg_type angle_deg;

  // setters for named parameter idiom
  Type & set__angle_deg(
    const double & _arg)
  {
    this->angle_deg = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__my_package_interfaces__srv__DxlSetAngle_Request
    std::shared_ptr<my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__my_package_interfaces__srv__DxlSetAngle_Request
    std::shared_ptr<my_package_interfaces::srv::DxlSetAngle_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const DxlSetAngle_Request_ & other) const
  {
    if (this->angle_deg != other.angle_deg) {
      return false;
    }
    return true;
  }
  bool operator!=(const DxlSetAngle_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct DxlSetAngle_Request_

// alias to use template instance with default allocator
using DxlSetAngle_Request =
  my_package_interfaces::srv::DxlSetAngle_Request_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace my_package_interfaces


#ifndef _WIN32
# define DEPRECATED__my_package_interfaces__srv__DxlSetAngle_Response __attribute__((deprecated))
#else
# define DEPRECATED__my_package_interfaces__srv__DxlSetAngle_Response __declspec(deprecated)
#endif

namespace my_package_interfaces
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct DxlSetAngle_Response_
{
  using Type = DxlSetAngle_Response_<ContainerAllocator>;

  explicit DxlSetAngle_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->success = false;
      this->message = "";
    }
  }

  explicit DxlSetAngle_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : message(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->success = false;
      this->message = "";
    }
  }

  // field types and members
  using _success_type =
    bool;
  _success_type success;
  using _message_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _message_type message;

  // setters for named parameter idiom
  Type & set__success(
    const bool & _arg)
  {
    this->success = _arg;
    return *this;
  }
  Type & set__message(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->message = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__my_package_interfaces__srv__DxlSetAngle_Response
    std::shared_ptr<my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__my_package_interfaces__srv__DxlSetAngle_Response
    std::shared_ptr<my_package_interfaces::srv::DxlSetAngle_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const DxlSetAngle_Response_ & other) const
  {
    if (this->success != other.success) {
      return false;
    }
    if (this->message != other.message) {
      return false;
    }
    return true;
  }
  bool operator!=(const DxlSetAngle_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct DxlSetAngle_Response_

// alias to use template instance with default allocator
using DxlSetAngle_Response =
  my_package_interfaces::srv::DxlSetAngle_Response_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace my_package_interfaces

namespace my_package_interfaces
{

namespace srv
{

struct DxlSetAngle
{
  using Request = my_package_interfaces::srv::DxlSetAngle_Request;
  using Response = my_package_interfaces::srv::DxlSetAngle_Response;
};

}  // namespace srv

}  // namespace my_package_interfaces

#endif  // MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__STRUCT_HPP_
