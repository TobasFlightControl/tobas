// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hardware_common/t1_pwm_driver_node.hpp>

namespace tobas::fc1xx
{
class PwmDriverNode : public hardware::T1PwmDriverNode
{
  using super = hardware::T1PwmDriverNode;

public:
  explicit PwmDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc1xx_pwm_driver", "/dev/spidev1.1", _options)
  {
  }
};
}  // namespace tobas::fc1xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc1xx::PwmDriverNode)
