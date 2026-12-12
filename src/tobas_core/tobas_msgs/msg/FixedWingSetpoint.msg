# SPDX-License-Identifier: Apache-2.0
# Copyright (C) 2026 Tobas, Inc.

std_msgs/Header header

float64 vel_x           # Target linear velocity expressed in the yaw-rotated global frame [m/s]
float64 vel_z           # Target linear velocity expressed in the yaw-rotated global frame [m/s]
float64 acc_x           # Target linear acceleration expressed in the yaw-rotated global frame [m/s]
float64 acc_z           # Target linear acceleration expressed in the yaw-rotated global frame [m/s]
float64 beta            # Target side slip angle [rad]
float64 beta_dot        # Target side slip angle rate [rad/s]
