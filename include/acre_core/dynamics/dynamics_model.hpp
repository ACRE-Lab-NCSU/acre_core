/**
 *  @file dynamics_model.hpp
 *  @brief Abstract interface for control-affine dynamics models: x_dot = f(x) + g(x) u.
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

#include <memory>
#include <string>

#include <Eigen/Dense>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace acre_core {

/**
 *  @class DynamicsModel
 *  @brief A control-affine dynamics model x_dot = f(x) + g(x) u.
 *
 *  Implementations describe one robot and are shared between controllers and
 *  safety filters so both agree on the model. Load built-in models by name with
 *  pluginlib ("acre_core::Unicycle"), construct them directly, or use them from
 *  Python through acre_core.dynamics.
 *
 *  Conventions:
 *   - State and input vectors are expressed in the world (odom) frame unless a model says otherwise.
 *   - Twist commands are body-frame (base_link), the standard cmd_vel convention.
 *   - Odometry twist is body-frame (child_frame_id), the standard nav_msgs convention.
 */
class DynamicsModel {
public:
  using SharedPtr = std::shared_ptr<DynamicsModel>;

  virtual ~DynamicsModel() = default;

  /**
   * @brief Reads model parameters from a node. Called once after pluginlib construction.
   * @param node Node to declare and read parameters on.
   * @param name Parameter namespace for this model (parameters are read as "<name>.<param>").
   */
  virtual void configure(rclcpp::Node& node, const std::string& name) = 0;

  /// @return Dimension of the state vector x.
  virtual int state_dim() const = 0;

  /// @return Dimension of the input vector u.
  virtual int input_dim() const = 0;

  /**
   * @brief Extracts the model state from an odometry message.
   * @param odom Robot odometry.
   * @return State vector x of size state_dim().
   */
  virtual Eigen::VectorXd state_from_odom(const nav_msgs::msg::Odometry& odom) const = 0;

  /// @return Drift term f(x), size state_dim().
  virtual Eigen::VectorXd f(const Eigen::VectorXd& x) const = 0;

  /// @return Input matrix g(x), size state_dim() x input_dim().
  virtual Eigen::MatrixXd g(const Eigen::VectorXd& x) const = 0;

  /**
   * @brief World-frame point on the robot where workspace quantities (e.g. a map SDF) are evaluated.
   * @param x State vector.
   * @return Point p(x) as (x, y, z).
   */
  virtual Eigen::Vector3d query_point(const Eigen::VectorXd& x) const = 0;

  /**
   * @brief Jacobian of query_point with respect to the state.
   *        A workspace barrier h(p) has state gradient grad_x h = J(x)^T grad_p h.
   * @param x State vector.
   * @return dp/dx, size 3 x state_dim().
   */
  virtual Eigen::MatrixXd query_jacobian(const Eigen::VectorXd& x) const = 0;

  /**
   * @brief Number of time derivatives of query_point before the input u appears.
   *        1 means a workspace barrier gives a constraint directly on u (standard CBF);
   *        2 or more needs a high-order CBF.
   */
  virtual int query_relative_degree() const = 0;

  /**
   * @brief Converts a body-frame velocity command into the model's input vector u.
   * @param x Current state (needed for frame changes or velocity-to-acceleration conversion).
   * @param cmd Body-frame velocity command.
   * @return Input u of size input_dim().
   */
  virtual Eigen::VectorXd input_from_twist(const Eigen::VectorXd& x,
                                           const geometry_msgs::msg::Twist& cmd) const = 0;

  /**
   * @brief Converts the model's input vector u into a body-frame velocity command.
   * @param x Current state.
   * @param u Input vector of size input_dim().
   * @return Body-frame velocity command.
   */
  virtual geometry_msgs::msg::Twist twist_from_input(const Eigen::VectorXd& x,
                                                     const Eigen::VectorXd& u) const = 0;

  /**
   * @brief How the input moves the query point when the query point has relative degree 1:
   *        p_dot = J(x) f(x) + J(x) g(x) u. Returns J(x) g(x), size 3 x input_dim().
   *        A workspace CBF uses L_g h = grad_p h^T J(x) g(x).
   */
  Eigen::MatrixXd query_input_matrix(const Eigen::VectorXd& x) const
  {
    return query_jacobian(x) * g(x);
  }

protected:
  DynamicsModel() = default;
};

}  // namespace acre_core
