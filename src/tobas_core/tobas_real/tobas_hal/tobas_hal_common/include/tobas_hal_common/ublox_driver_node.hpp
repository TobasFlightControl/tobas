// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <map>
#include <memory>
#include <string>

#include <tobas_ic_drivers/ublox/gnss_receiver.hpp>
#include <tobas_ic_drivers/ublox/ubx_payload.hpp>
#include <tobas_ic_drivers/ublox/ubx_transport.hpp>
#include <tobas_ic_drivers/ublox/ubx_types.hpp>
#include <tobas_node/node.hpp>

#include <tobas_msgs_adapter/gnss.hpp>
#include <tobas_real_msgs/msg/rtcm_packet.hpp>
#include <tobas_real_msgs/msg/rtcm_status.hpp>

namespace tobas::hal
{
/** Publish u-blox GNSS measurements and forward RTCM corrections over the supplied transport. */
class UbloxDriverNode : public BaseNode
{
  using self = UbloxDriverNode;
  using super = BaseNode;

public:
  explicit UbloxDriverNode(
    const std::string& _name,
    std::unique_ptr<ublox::UbxTransport> _transport,
    const rclcpp::NodeOptions& _options);

private:
  bool initialize();
  bool configure();
  void warnUnnecessaryUbxMessage();

  void rtcmCorrectionCb(const tobas_real_msgs::msg::RtcmPacket::ConstSharedPtr& _rtcm_correction);

  void initializeTimerCb();
  void mainTimerCb();

  ublox::GnssReceiver gnss_;
  const bool publish_rtcm_status_;

  ublox::payload::NAV_PVT nav_pvt_;
  ublox::payload::NAV_COV nav_cov_;
  ublox::payload::RXM_RTCM rxm_rtcm_;
  ublox::payload::RXM_COR rxm_cor_;

  std::map<ublox::UbxNavId, bool> is_received_;

  ros2::PublisherPtr<tobas_msgs::Gnss> gnss_pub_;
  ros2::PublisherPtr<tobas_real_msgs::msg::RtcmStatus> rtcm_status_pub_;
  ros2::SubscriberPtr<tobas_real_msgs::msg::RtcmPacket> rtcm_correction_sub_;
  ros2::TimerPtr initialize_timer_, main_timer_;
};
}  // namespace tobas::hal
