/**
 *  @file unicycle.cpp
 *  @brief Unicycle kinematics evaluated at a lookahead point in front of the robot.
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

#include "acre_core/dynamics/unicycle.hpp"

#include <cmath>
#include <stdexcept>

#include <pluginlib/class_list_macros.hpp>

#include "acre_core/dynamics/planar.hpp"

namespace acre_core {

Unicycle::Unicycle(double lookahead) : lookahead_(lookahead)
{
  if (lookahead_ <= 0.0) {
    throw std::invalid_argument("Unicycle lookahead must be > 0.0");
  }
}

void Unicycle::configure(rclcpp::Node& node, const std::string& name)
{
  const std::string param = name + ".lookahead";
  if (!node.has_parameter(param)) {
    node.declare_parameter(param, lookahead_);
  }
  node.get_parameter(param, lookahead_);

  if (lookahead_ <= 0.0) {
    RCLCPP_ERROR(node.get_logger(), "%s must be > 0.0, got %f.", param.c_str(), lookahead_);
    throw std::invalid_argument("Invalid " + param + " parameter");
  }
}

Eigen::VectorXd Unicycle::state_from_odom(const nav_msgs::msg::Odometry& odom) const
{
  Eigen::VectorXd x(3);
  x << odom.pose.pose.position.x,
       odom.pose.pose.position.y,
       planar::yaw_from_quaternion(odom.pose.pose.orientation);
  return x;
}

Eigen::VectorXd Unicycle::f(const Eigen::VectorXd& /*x*/) const
{
  return Eigen::VectorXd::Zero(3);  // driftless
}

Eigen::MatrixXd Unicycle::g(const Eigen::VectorXd& x) const
{
  const double theta = x(2);
  Eigen::MatrixXd g(3, 2);
  g << std::cos(theta), 0.0,
       std::sin(theta), 0.0,
       0.0,             1.0;
  return g;
}

Eigen::Vector3d Unicycle::query_point(const Eigen::VectorXd& x) const
{
  const double theta = x(2);
  return {x(0) + lookahead_ * std::cos(theta),
          x(1) + lookahead_ * std::sin(theta),
          0.0};
}

Eigen::MatrixXd Unicycle::query_jacobian(const Eigen::VectorXd& x) const
{
  const double theta = x(2);
  Eigen::MatrixXd J(3, 3);
  J << 1.0, 0.0, -lookahead_ * std::sin(theta),
       0.0, 1.0,  lookahead_ * std::cos(theta),
       0.0, 0.0,  0.0;
  return J;
}

Eigen::VectorXd Unicycle::input_from_twist(const Eigen::VectorXd& /*x*/,
                                           const geometry_msgs::msg::Twist& cmd) const
{
  Eigen::VectorXd u(2);
  u << cmd.linear.x, cmd.angular.z;
  return u;
}

geometry_msgs::msg::Twist Unicycle::twist_from_input(const Eigen::VectorXd& /*x*/,
                                                     const Eigen::VectorXd& u) const
{
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = u(0);
  cmd.angular.z = u(1);
  return cmd;
}

Eigen::Vector2d Unicycle::input_from_point_velocity(const Eigen::VectorXd& x,
                                                    const Eigen::Vector2d& s_dot) const
{
  const double theta = x(2);
  Eigen::Matrix2d R_inverse;
  R_inverse <<  std::cos(theta),               std::sin(theta),
               -std::sin(theta) / lookahead_,  std::cos(theta) / lookahead_;
  return R_inverse * s_dot;
}

}  // namespace acre_core

PLUGINLIB_EXPORT_CLASS(acre_core::Unicycle, acre_core::DynamicsModel)
