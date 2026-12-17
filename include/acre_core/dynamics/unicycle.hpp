/**
 *  @file unicycle.hpp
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

#pragma once

#include "acre_core/dynamics/dynamics_model.hpp"

namespace acre_core {

/**
 *  @class Unicycle
 *  @brief Unicycle model with state x = [x, y, theta] and input u = [v, omega].
 *
 *  Workspace quantities are evaluated at the lookahead point
 *  p = (x + l cos(theta), y + l sin(theta)), which makes p directly
 *  controllable by both v and omega (see doi: 10.1109/MCS.2019.2949973).
 *
 *  Parameters: "<name>.lookahead" (m, default 0.15).
 */
class Unicycle : public DynamicsModel {
public:
  /// @brief Default constructor for pluginlib. Call configure() before use.
  Unicycle() = default;

  /**
   * @brief Constructs a model with a fixed lookahead distance.
   * @param lookahead Distance l from the robot center to the lookahead point, in meters (> 0).
   * @throw std::invalid_argument if lookahead <= 0.
   */
  explicit Unicycle(double lookahead);

  void configure(rclcpp::Node& node, const std::string& name) override;

  int state_dim() const override { return 3; }
  int input_dim() const override { return 2; }
  int query_relative_degree() const override { return 1; }

  Eigen::VectorXd state_from_odom(const nav_msgs::msg::Odometry& odom) const override;
  Eigen::VectorXd f(const Eigen::VectorXd& x) const override;
  Eigen::MatrixXd g(const Eigen::VectorXd& x) const override;
  Eigen::Vector3d query_point(const Eigen::VectorXd& x) const override;
  Eigen::MatrixXd query_jacobian(const Eigen::VectorXd& x) const override;
  Eigen::VectorXd input_from_twist(const Eigen::VectorXd& x,
                                   const geometry_msgs::msg::Twist& cmd) const override;
  geometry_msgs::msg::Twist twist_from_input(const Eigen::VectorXd& x,
                                             const Eigen::VectorXd& u) const override;

  /**
   * @brief Maps a desired lookahead-point velocity to unicycle inputs (the R^-1 term in a
   *        lookahead P controller): u = [v, omega] such that p_dot = s_dot.
   * @param x State vector.
   * @param s_dot Desired planar velocity of the lookahead point.
   * @return Input u = [v, omega].
   */
  Eigen::Vector2d input_from_point_velocity(const Eigen::VectorXd& x,
                                            const Eigen::Vector2d& s_dot) const;

  /// @return Lookahead distance l in meters.
  double lookahead() const { return lookahead_; }

private:
  double lookahead_ = 0.15;
};

}  // namespace acre_core
