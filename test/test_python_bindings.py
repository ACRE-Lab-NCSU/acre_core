"""
Tests for the acre_core Python bindings.
"""

import math

import numpy as np
import pytest
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from acre_core.dynamics import DynamicsModel, Unicycle


def make_odom(x, y, yaw, vx=0.0, vy=0.0, wz=0.0):
    odom = Odometry()
    odom.pose.pose.position.x = x
    odom.pose.pose.position.y = y
    odom.pose.pose.orientation.z = math.sin(yaw / 2)
    odom.pose.pose.orientation.w = math.cos(yaw / 2)
    odom.twist.twist.linear.x = vx
    odom.twist.twist.linear.y = vy
    odom.twist.twist.angular.z = wz
    return odom


def test_unicycle_matches_hand_written_math():
    model = Unicycle(lookahead=0.15)
    x = model.state_from_odom(make_odom(1.0, 2.0, 0.5))
    assert isinstance(x, np.ndarray)
    np.testing.assert_allclose(x, [1.0, 2.0, 0.5], atol=1e-12)

    theta, l = 0.5, 0.15
    np.testing.assert_allclose(model.g(x), [[math.cos(theta), 0], [math.sin(theta), 0], [0, 1]])

    s_dot = np.array([0.2, -0.1])
    R_inverse = np.array([[math.cos(theta), math.sin(theta)],
                          [-math.sin(theta) / l, math.cos(theta) / l]])
    np.testing.assert_allclose(model.input_from_point_velocity(x, s_dot), R_inverse @ s_dot)


def test_twist_is_returned_as_rclpy_message():
    model = Unicycle()
    cmd = model.twist_from_input(np.zeros(3), np.array([0.4, -0.3]))
    assert isinstance(cmd, Twist)
    assert cmd.linear.x == pytest.approx(0.4)
    assert cmd.angular.z == pytest.approx(-0.3)


def test_wrong_message_type_is_rejected():
    with pytest.raises(TypeError):
        Unicycle().state_from_odom(Twist())


def test_input_twist_round_trip():
    model = Unicycle(0.15)
    x = model.state_from_odom(make_odom(0.3, -0.7, 1.1, 0.2, 0.1, 0.3))
    u = np.linspace(0.1, 0.4, model.input_dim())
    np.testing.assert_allclose(model.input_from_twist(x, model.twist_from_input(x, u)), u, atol=1e-9)


class PythonHolonomicModel(DynamicsModel):
    """A model written in Python, used through the C++ interface."""
    def __init__(self):
        super().__init__()

    def state_dim(self): return 3
    def input_dim(self): return 3
    def query_relative_degree(self): return 1
    def state_from_odom(self, odom):
        p = odom.pose.pose.position
        return np.array([p.x, p.y, 0.0])
    def f(self, x): return np.zeros(3)
    def g(self, x): return np.eye(3)
    def query_point(self, x): return np.array([x[0], x[1], 0.0])
    def query_jacobian(self, x): return np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 0]])
    def input_from_twist(self, x, cmd): return np.array([cmd.linear.x, cmd.linear.y, cmd.angular.z])
    def twist_from_input(self, x, u):
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = float(u[0]), float(u[1]), float(u[2])
        return cmd


def test_python_subclass_is_called_from_cpp():
    model = PythonHolonomicModel()
    x = np.array([1.0, 2.0, 0.0])
    # query_input_matrix is implemented in C++ and calls the Python overrides
    np.testing.assert_allclose(model.query_input_matrix(x), [[1, 0, 0], [0, 1, 0], [0, 0, 0]])
