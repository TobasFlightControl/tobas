// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hardware_common/t1_dshot_driver_node.hpp>

namespace tobas::fc1xx
{
class DShotDriverNode : public hardware::T1DShotDriverNode
{
  using super = hardware::T1DShotDriverNode;

public:
  explicit DShotDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc1xx_dshot_driver", "/dev/spidev1.0", _options)
  {
  }
};
}  // namespace tobas::fc1xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc1xx::DShotDriverNode)
