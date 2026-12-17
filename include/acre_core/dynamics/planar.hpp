/**
 *  @file planar.hpp
 *  @brief Small helpers for planar (SE(2)) models.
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
 */

#pragma once

#include <cmath>

#include <geometry_msgs/msg/quaternion.hpp>

namespace acre_core::planar {

/// @return Yaw (rotation about z) of a quaternion, in radians.
inline double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace acre_core::planar
