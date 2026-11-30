// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_constants/ros.hpp>
#include <tobas_node/node.hpp>

#include <tobas_msgs/msg/rtcm_packet.hpp>
#include <tobas_msgs_adapter/gnss.hpp>

#include "tobas_ntrip_client/nmea_utils.hpp"
#include "tobas_ntrip_client/ntrip_client.hpp"

using namespace std::chrono_literals;

namespace tobas::ntrip
{
class NtripClientNode : public BaseNode
{
  using self = NtripClientNode;
  using super = BaseNode;

public:
  explicit NtripClientNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  // rosparams
  std::string server_ip_;
  int server_port_;
  std::string mount_point_;
  std::string user_name_;
  std::string password_;

  NtripClient ntrip_client_;
  tobas_msgs::Gnss::ConstSharedPtr gnss_;

  ros2::PublisherPtr<tobas_msgs::msg::RtcmPacket> rtcm_pub_;
  ros2::SubscriberPtr<tobas_msgs::Gnss> gnss_sub_;
  ros2::TimerPtr initialize_timer_, receive_timer_, position_timer_;

  bool positionAvailable() const;
  bool initializeNtripClient();
  void startCommunication();
  void scheduleReconnect();

  void gnssSubCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss);

  void initializeTimerCb();
  void receiveTimerCb();
  void positionTimerCb();
};

NtripClientNode::NtripClientNode(const rclcpp::NodeOptions& _options) : super("ntrip_client", _options)
{
  server_ip_ = getStringParam("server_ip", "rtk2go.com");  // Ref: http://rtk2go.com
  server_port_ = static_cast<int>(getIntParam("server_port", 2101));
  mount_point_ = getStringParam("mount_point", "");
  user_name_ = getStringParam("user_name", "");
  password_ = getStringParam("password", "");

  rtcm_pub_ = createPublisher<tobas_msgs::msg::RtcmPacket>(
    topic::kRtcmCorrection,
    false,  // Latch
    true,   // Reliable
    100     // Deep enough not to drop the burst of RTCM messages in one epoch
  );

  gnss_sub_ = createSubscriber<tobas_msgs::Gnss>(topic::kGnss, &self::gnssSubCb, this);

  initialize_timer_ = createTimer(5s, &self::initializeTimerCb, this, false);
  receive_timer_ = createTimer(20ms, &self::receiveTimerCb, this, false);
  position_timer_ = createTimer(1s, &self::positionTimerCb, this, false);
}

bool NtripClientNode::positionAvailable() const
{
  return gnss_ && gnss_->fix_type >= tobas_msgs::msg::Gnss::FIX_2D;
}

bool NtripClientNode::initializeNtripClient()
{
  if (!positionAvailable()) {
    TOBAS_WARN("Cannot initialize the NTRIP client because the GNSS position is unavailable.");
    return false;
  }

  if (!ntrip_client_.initialize(
        server_ip_.c_str(),
        server_port_,
        mount_point_.c_str(),
        user_name_.c_str(),
        password_.c_str(),
        gnss_->latitude,
        gnss_->longitude)) {
    TOBAS_WARN("Failed to connect to the NTRIP caster. Retrying...");
    return false;
  }

  return true;
}

void NtripClientNode::startCommunication()
{
  initialize_timer_->cancel();

  receive_timer_->reset();
  position_timer_->reset();
}

void NtripClientNode::scheduleReconnect()
{
  receive_timer_->cancel();
  position_timer_->cancel();

  if (initialize_timer_->is_canceled()) {
    initialize_timer_->reset();
  }
}

void NtripClientNode::gnssSubCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss)
{
  gnss_ = _gnss;

  // Start communication as soon as a position is available, unless a retry is already scheduled.
  if (!ntrip_client_.isConnected() && initialize_timer_->is_canceled() && positionAvailable()) {
    if (initializeNtripClient()) {
      startCommunication();
    }
    else {
      scheduleReconnect();
    }
  }
}

void NtripClientNode::initializeTimerCb()
{
  if (initializeNtripClient()) {
    startCommunication();
  }
}

void NtripClientNode::receiveTimerCb()
{
  const auto packets = ntrip_client_.receiveRtcmData();
  for (const auto& packet : packets) {
    auto msg = std::make_unique<tobas_msgs::msg::RtcmPacket>();
    msg->header.stamp = now();
    msg->data = packet;
    rtcm_pub_->publish(std::move(msg));
  }

  if (!ntrip_client_.isConnected()) {
    TOBAS_WARN("Connection to the NTRIP caster was lost. Retrying...");
    scheduleReconnect();
  }
}

void NtripClientNode::positionTimerCb()
{
  if (!positionAvailable()) {
    return;
  }

  const auto gga = nmea::createGgaSentence(*gnss_);
  if (!ntrip_client_.sendNmeaGga(gga)) {
    TOBAS_WARN("Failed to send NMEA GGA to the NTRIP caster. Retrying...");
    scheduleReconnect();
  }
}
}  // namespace tobas::ntrip

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::ntrip::NtripClientNode)
