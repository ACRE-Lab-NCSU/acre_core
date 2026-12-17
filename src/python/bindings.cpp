/**
 *  @file bindings.cpp
 *  @brief Python bindings for acre_core (imported as acre_core.dynamics).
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

#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>

#include "acre_core/dynamics/dynamics_model.hpp"
#include "acre_core/dynamics/unicycle.hpp"
#include "acre_core/python/ros_message_caster.hpp"

namespace py = pybind11;
using namespace acre_core;

/**
 *  @class PyDynamicsModel
 *  @brief Trampoline so Python classes can subclass DynamicsModel and be used from C++.
 *
 *  Python models set their parameters in __init__; configure() is a no-op for them.
 */
class PyDynamicsModel : public DynamicsModel {
public:
  PyDynamicsModel() = default;

  void configure(rclcpp::Node& /*node*/, const std::string& /*name*/) override {}

  int state_dim() const override
  { PYBIND11_OVERRIDE_PURE(int, DynamicsModel, state_dim, ); }

  int input_dim() const override
  { PYBIND11_OVERRIDE_PURE(int, DynamicsModel, input_dim, ); }

  int query_relative_degree() const override
  { PYBIND11_OVERRIDE_PURE(int, DynamicsModel, query_relative_degree, ); }

  Eigen::VectorXd state_from_odom(const nav_msgs::msg::Odometry& odom) const override
  { PYBIND11_OVERRIDE_PURE(Eigen::VectorXd, DynamicsModel, state_from_odom, odom); }

  Eigen::VectorXd f(const Eigen::VectorXd& x) const override
  { PYBIND11_OVERRIDE_PURE(Eigen::VectorXd, DynamicsModel, f, x); }

  Eigen::MatrixXd g(const Eigen::VectorXd& x) const override
  { PYBIND11_OVERRIDE_PURE(Eigen::MatrixXd, DynamicsModel, g, x); }

  Eigen::Vector3d query_point(const Eigen::VectorXd& x) const override
  { PYBIND11_OVERRIDE_PURE(Eigen::Vector3d, DynamicsModel, query_point, x); }

  Eigen::MatrixXd query_jacobian(const Eigen::VectorXd& x) const override
  { PYBIND11_OVERRIDE_PURE(Eigen::MatrixXd, DynamicsModel, query_jacobian, x); }

  Eigen::VectorXd input_from_twist(const Eigen::VectorXd& x,
                                   const geometry_msgs::msg::Twist& cmd) const override
  { PYBIND11_OVERRIDE_PURE(Eigen::VectorXd, DynamicsModel, input_from_twist, x, cmd); }

  geometry_msgs::msg::Twist twist_from_input(const Eigen::VectorXd& x,
                                             const Eigen::VectorXd& u) const override
  { PYBIND11_OVERRIDE_PURE(geometry_msgs::msg::Twist, DynamicsModel, twist_from_input, x, u); }
};

PYBIND11_MODULE(_acre_core, m)
{
  m.doc() = "acre_core C++ bindings. Import through acre_core.dynamics.";

  py::class_<DynamicsModel, PyDynamicsModel, std::shared_ptr<DynamicsModel>>(m, "DynamicsModel",
      "Control-affine dynamics model x_dot = f(x) + g(x) u. Subclass in Python to define a new model.")
    .def(py::init<>())
    .def("state_dim", &DynamicsModel::state_dim)
    .def("input_dim", &DynamicsModel::input_dim)
    .def("query_relative_degree", &DynamicsModel::query_relative_degree)
    .def("state_from_odom", &DynamicsModel::state_from_odom, py::arg("odom"),
         "State vector x from a nav_msgs/Odometry.")
    .def("f", &DynamicsModel::f, py::arg("x"), "Drift term f(x).")
    .def("g", &DynamicsModel::g, py::arg("x"), "Input matrix g(x).")
    .def("query_point", &DynamicsModel::query_point, py::arg("x"),
         "World-frame point where workspace barriers are evaluated.")
    .def("query_jacobian", &DynamicsModel::query_jacobian, py::arg("x"),
         "Jacobian of query_point with respect to x (3 x state_dim).")
    .def("query_input_matrix", &DynamicsModel::query_input_matrix, py::arg("x"),
         "J(x) g(x): how the input moves the query point (3 x input_dim).")
    .def("input_from_twist", &DynamicsModel::input_from_twist, py::arg("x"), py::arg("cmd"),
         "Input vector u from a body-frame geometry_msgs/Twist.")
    .def("twist_from_input", &DynamicsModel::twist_from_input, py::arg("x"), py::arg("u"),
         "Body-frame geometry_msgs/Twist from an input vector u.");

  py::class_<Unicycle, DynamicsModel, std::shared_ptr<Unicycle>>(m, "Unicycle",
      "Unicycle x = [x, y, theta], u = [v, omega], evaluated at a lookahead point.")
    .def(py::init<double>(), py::arg("lookahead") = 0.15)
    .def_property_readonly("lookahead", &Unicycle::lookahead)
    .def("input_from_point_velocity", &Unicycle::input_from_point_velocity,
         py::arg("x"), py::arg("s_dot"),
         "u = [v, omega] that moves the lookahead point with velocity s_dot (R_inverse @ s_dot).");
}
