// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_hardware_common/ism330dlc_driver_node.hpp>
#include <tobas_kdl/rotation.hpp>

namespace tobas::fc1xx
{
class ImuDriverNode : public hardware::ISM330DLCDriverNode
{
  using super = hardware::ISM330DLCDriverNode;

public:
  explicit ImuDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc1xx_imu_driver", "/dev/spidev0.0", kdl::Rotation::Identity(), _options)
  {
  }
};
}  // namespace tobas::fc1xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc1xx::ImuDriverNode)
