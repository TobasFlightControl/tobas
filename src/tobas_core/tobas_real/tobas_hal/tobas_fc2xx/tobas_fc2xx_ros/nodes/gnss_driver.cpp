// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <memory>

#include <tobas_hal_common/ublox_driver_node.hpp>
#include <tobas_ic_drivers/ublox/ubx_transport_spi.hpp>

namespace tobas::fc2xx
{
class GnssDriverNode : public hal::UbloxDriverNode
{
  using super = hal::UbloxDriverNode;

public:
  explicit GnssDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions())
    : super("fc2xx_gnss_driver", std::make_unique<ublox::UbxTransportSpi>("/dev/spidev1.0"), _options)
  {
  }
};
}  // namespace tobas::fc2xx

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fc2xx::GnssDriverNode)
