// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hal_common/t2_pwm_batt_imu_driver_node.hpp>

namespace tobas::fc3xx
{
class PwmBattImuDriverNode : public hal::T2PwmBattImuDriverNode
{
  using super = hal::T2PwmBattImuDriverNode;

public:
  explicit PwmBattImuDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc3xx_pwm_batt_imu_driver", "/dev/spidev1.1", _options)
  {
  }
};
}  // namespace tobas::fc3xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc3xx::PwmBattImuDriverNode)
