// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hardware_common/t2_pwm_batt_imu_driver_node.hpp>

namespace tobas::fc2xx
{
class PwmBattImuDriverNode : public hardware::T2PwmBattImuDriverNode
{
  using super = hardware::T2PwmBattImuDriverNode;

public:
  explicit PwmBattImuDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc2xx_pwm_batt_imu_driver", "/dev/spidev0.1", _options)
  {
  }
};
}  // namespace tobas::fc2xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc2xx::PwmBattImuDriverNode)
