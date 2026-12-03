// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hal_common/t2_dshot_driver_node.hpp>

namespace tobas::fc2xx
{
class DShotDriverNode : public hal::T2DShotDriverNode
{
  using super = hal::T2DShotDriverNode;

public:
  explicit DShotDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc2xx_dshot_driver", "/dev/spidev0.0", _options)
  {
  }
};
}  // namespace tobas::fc2xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc2xx::DShotDriverNode)
