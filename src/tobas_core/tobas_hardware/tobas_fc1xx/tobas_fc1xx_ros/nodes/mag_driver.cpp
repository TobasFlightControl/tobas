// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hardware_common/iis2mdc_driver_node.hpp>
#include <tobas_kdl/rotation.hpp>

namespace tobas::fc1xx
{
class MagDriverNode : public hardware::IIS2MDCDriverNode
{
  using super = hardware::IIS2MDCDriverNode;

public:
  explicit MagDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc1xx_mag_driver", "/dev/i2c-1", kdl::Rotation::Identity(), _options)
  {
  }
};
}  // namespace tobas::fc1xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc1xx::MagDriverNode)
