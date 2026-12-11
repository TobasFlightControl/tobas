// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_ros2_tools/qos.hpp"

namespace tobas::ros2::qos
{
BestEffortLatestQoS::BestEffortLatestQoS() : rclcpp::QoS(1)
{
  durability_volatile().best_effort();
}

LatchedStateQoS::LatchedStateQoS() : rclcpp::QoS(1)
{
  transient_local().reliable();
}

ReliableStreamQoS::ReliableStreamQoS() : rclcpp::QoS(100)
{
  durability_volatile().reliable();
}
}  // namespace tobas::ros2::qos
