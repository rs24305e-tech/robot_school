// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from my_package_interfaces:srv/DxlSetAngle.idl
// generated code does not contain a copyright notice

#ifndef MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__BUILDER_HPP_
#define MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "my_package_interfaces/srv/detail/dxl_set_angle__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace my_package_interfaces
{

namespace srv
{

namespace builder
{

class Init_DxlSetAngle_Request_angle_deg
{
public:
  Init_DxlSetAngle_Request_angle_deg()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::my_package_interfaces::srv::DxlSetAngle_Request angle_deg(::my_package_interfaces::srv::DxlSetAngle_Request::_angle_deg_type arg)
  {
    msg_.angle_deg = std::move(arg);
    return std::move(msg_);
  }

private:
  ::my_package_interfaces::srv::DxlSetAngle_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::my_package_interfaces::srv::DxlSetAngle_Request>()
{
  return my_package_interfaces::srv::builder::Init_DxlSetAngle_Request_angle_deg();
}

}  // namespace my_package_interfaces


namespace my_package_interfaces
{

namespace srv
{

namespace builder
{

class Init_DxlSetAngle_Response_message
{
public:
  explicit Init_DxlSetAngle_Response_message(::my_package_interfaces::srv::DxlSetAngle_Response & msg)
  : msg_(msg)
  {}
  ::my_package_interfaces::srv::DxlSetAngle_Response message(::my_package_interfaces::srv::DxlSetAngle_Response::_message_type arg)
  {
    msg_.message = std::move(arg);
    return std::move(msg_);
  }

private:
  ::my_package_interfaces::srv::DxlSetAngle_Response msg_;
};

class Init_DxlSetAngle_Response_success
{
public:
  Init_DxlSetAngle_Response_success()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_DxlSetAngle_Response_message success(::my_package_interfaces::srv::DxlSetAngle_Response::_success_type arg)
  {
    msg_.success = std::move(arg);
    return Init_DxlSetAngle_Response_message(msg_);
  }

private:
  ::my_package_interfaces::srv::DxlSetAngle_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::my_package_interfaces::srv::DxlSetAngle_Response>()
{
  return my_package_interfaces::srv::builder::Init_DxlSetAngle_Response_success();
}

}  // namespace my_package_interfaces

#endif  // MY_PACKAGE_INTERFACES__SRV__DETAIL__DXL_SET_ANGLE__BUILDER_HPP_
