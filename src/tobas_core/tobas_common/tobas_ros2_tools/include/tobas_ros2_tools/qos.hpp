// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <rclcpp/qos.hpp>

namespace tobas::ros2::qos
{
/** The default Tobas topic QoS uses Best Effort, Volatile, and Keep Last with a depth of 1. */
class BestEffortLatestQoS : public rclcpp::QoS
{
public:
  explicit BestEffortLatestQoS();
};

/** Keep the latest state for late subscribers with Reliable, Transient Local, and Keep Last depth 1. */
class LatchedStateQoS : public rclcpp::QoS
{
public:
  explicit LatchedStateQoS();
};

/** Reliable, volatile QoS for streams, with a Keep Last depth of 100 to absorb bursts. */
class ReliableStreamQoS : public rclcpp::QoS
{
public:
  explicit ReliableStreamQoS();
};
}  // namespace tobas::ros2::qos
