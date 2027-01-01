# SPDX-License-Identifier: Apache-2.0
# Copyright (C) 2026 Tobas, Inc.

std_msgs/Header header

uint8 state
uint8 UNKNOWN = 0
uint8 AIRBORNE = 1
uint8 LANDING_SUSPECT = 2
uint8 LANDED = 3
