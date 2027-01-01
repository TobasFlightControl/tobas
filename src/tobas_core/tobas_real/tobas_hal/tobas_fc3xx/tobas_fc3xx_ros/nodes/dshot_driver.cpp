// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hal_common/t2_dshot_driver_node.hpp>

namespace tobas::fc3xx
{
class DShotDriverNode : public hal::T2DShotDriverNode
{
  using super = hal::T2DShotDriverNode;

public:
  explicit DShotDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc3xx_dshot_driver", "/dev/spidev1.0", _options)
  {
  }
};
}  // namespace tobas::fc3xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc3xx::DShotDriverNode)
