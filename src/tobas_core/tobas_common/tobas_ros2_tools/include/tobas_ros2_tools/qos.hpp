// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <rclcpp/qos.hpp>

namespace tobas::ros2::qos
{
/** The default topic QoS. */
class DefaultQoS : public rclcpp::QoS
{
public:
  explicit DefaultQoS();
};

/** Reliably retain the latest state for late subscribers. */
class RetainedStateQoS : public rclcpp::QoS
{
public:
  explicit RetainedStateQoS();
};

/** Reliable, volatile QoS for streams, with a Keep Last depth of 100 to absorb bursts. */
class ReliableStreamQoS : public rclcpp::QoS
{
public:
  explicit ReliableStreamQoS();
};
}  // namespace tobas::ros2::qos
