// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hardware_common/t1_battery_driver_node.hpp>

namespace tobas::fc1xx
{
class BatteryDriverNode : public hardware::T1BatteryDriverNode
{
  using super = hardware::T1BatteryDriverNode;

public:
  explicit BatteryDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc1xx_battery_driver", "/dev/spidev0.1", _options)
  {
  }
};
}  // namespace tobas::fc1xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc1xx::BatteryDriverNode)
