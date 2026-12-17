/**
 *  @file ros_message_caster.hpp
 *  @brief pybind11 type caster that converts any ROS 2 message between rclpy and C++.
 *  @author Nicholas Sutton
 *  @date 2026-12-17
 *
 *  Copyright 2026 Nicholas Sutton
 *
 *  Licensed under the Apache License, Version 2.0 (the "License");
 *  you may not use this file except in compliance with the License.
 *  You may obtain a copy of the License at
 *
 *  http://www.apache.org/licenses/LICENSE-2.0
 *
 *  Include this in a pybind11 module and any function taking or returning a ROS message
 *  (e.g. nav_msgs::msg::Odometry) accepts and returns the matching rclpy message object.
 *  Messages are converted by CDR serialization, so every field is copied exactly.
 *  Other ACRE packages with their own bindings (e.g. acre_cbf barriers) can reuse it.
 */

#pragma once

#include <cstring>
#include <string>
#include <type_traits>

#include <pybind11/pybind11.h>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosidl_runtime_cpp/traits.hpp>

namespace acre_core::python {

/**
 * @brief Imports the rclpy message class for a ROS type name.
 * @param type_name Type name such as "nav_msgs/msg/Odometry".
 * @return The Python class, e.g. nav_msgs.msg.Odometry.
 */
inline pybind11::object ros_message_class(const std::string& type_name)
{
  const auto first = type_name.find('/');
  const auto last = type_name.rfind('/');
  const std::string module =
      type_name.substr(0, first) + "." + type_name.substr(first + 1, last - first - 1);
  return pybind11::module_::import(module.c_str()).attr(type_name.substr(last + 1).c_str());
}

}  // namespace acre_core::python

namespace pybind11::detail {

template <typename T>
struct type_caster<T, std::enable_if_t<rosidl_generator_traits::is_message<T>::value>> {
public:
  PYBIND11_TYPE_CASTER(T, const_name("RosMessage"));

  /// rclpy message -> C++ message
  bool load(handle src, bool /*convert*/)
  {
    try {
      object cls = acre_core::python::ros_message_class(rosidl_generator_traits::name<T>());
      if (!isinstance(src, cls)) return false;

      bytes data = module_::import("rclpy.serialization").attr("serialize_message")(src);
      char* buffer = nullptr;
      ssize_t length = 0;
      if (PyBytes_AsStringAndSize(data.ptr(), &buffer, &length) != 0) {
        throw error_already_set();
      }

      rclcpp::SerializedMessage serialized(static_cast<size_t>(length));
      auto& rcl_msg = serialized.get_rcl_serialized_message();
      std::memcpy(rcl_msg.buffer, buffer, static_cast<size_t>(length));
      rcl_msg.buffer_length = static_cast<size_t>(length);

      rclcpp::Serialization<T>().deserialize_message(&serialized, &value);
      return true;
    } catch (const error_already_set&) {
      return false;
    }
  }

  /// C++ message -> rclpy message
  static handle cast(const T& src, return_value_policy /*policy*/, handle /*parent*/)
  {
    rclcpp::SerializedMessage serialized;
    rclcpp::Serialization<T>().serialize_message(&src, &serialized);
    const auto& rcl_msg = serialized.get_rcl_serialized_message();

    bytes data(reinterpret_cast<const char*>(rcl_msg.buffer), rcl_msg.buffer_length);
    object cls = acre_core::python::ros_message_class(rosidl_generator_traits::name<T>());
    return module_::import("rclpy.serialization").attr("deserialize_message")(data, cls).release();
  }
};

}  // namespace pybind11::detail
