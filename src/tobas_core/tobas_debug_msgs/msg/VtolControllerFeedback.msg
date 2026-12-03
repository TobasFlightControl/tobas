# SPDX-License-Identifier: Apache-2.0
# Copyright (C) 2026 Tobas, Inc.

std_msgs/Header header

float64 vel_x           # linear velocity expressed in the yaw-rotated global frame [m/s]
float64 vel_z           # linear velocity expressed in the yaw-rotated global frame [m/s]
float64 alpha           # angle of attack [rad]
float64 beta            # side slip angle [rad]
float64 beta_dot        # side slip rate [rad/s]
float64 thrust          # thrust setpoint [N]
float64 thrust_angle    # thrust angle setpoint [rad]
