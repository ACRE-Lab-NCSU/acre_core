"""
Module: acre_core.dynamics
Author: Nicholas Sutton
Date: 2026-12-17
Description: Control-affine dynamics models x_dot = f(x) + g(x) u (C++ implementations).

Vectors are numpy arrays; odometry and twist arguments are regular rclpy messages.

    from acre_core.dynamics import Unicycle
    model = Unicycle(lookahead=0.15)
    x = model.state_from_odom(odom)

To define a new model in Python, subclass DynamicsModel, call super().__init__(),
and implement every method except query_input_matrix.

Copyright 2026 Nicholas Sutton

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

http://www.apache.org/licenses/LICENSE-2.0
"""

from acre_core._acre_core import DynamicsModel, Unicycle

__all__ = ["DynamicsModel", "Unicycle"]
