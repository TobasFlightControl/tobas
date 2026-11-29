// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hardware_common/ilps22qs_driver_node.hpp>

namespace tobas::fc2xx
{
class BaroDriverNode : public hardware::ILPS22QSDriverNode
{
  using super = hardware::ILPS22QSDriverNode;

public:
  explicit BaroDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc2xx_baro_driver", "/dev/i2c-1", _options)
  {
  }
};
}  // namespace tobas::fc2xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc2xx::BaroDriverNode)
