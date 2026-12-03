// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hardware_common/iis2mdc_driver_node.hpp>
#include <tobas_kdl/rotation.hpp>

namespace tobas::fc2xx
{
class MagDriverNode : public hardware::IIS2MDCDriverNode
{
  using super = hardware::IIS2MDCDriverNode;

public:
  explicit MagDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc2xx_mag_driver", "/dev/i2c-1", kdl::Rotation(0, -1, 0, -1, 0, 0, 0, 0, -1), _options)
  {
  }
};
}  // namespace tobas::fc2xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc2xx::MagDriverNode)
