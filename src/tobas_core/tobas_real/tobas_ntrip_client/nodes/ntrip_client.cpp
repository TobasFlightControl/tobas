// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <chrono>
#include <expected>
#include <optional>
#include <utility>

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

  tobas_msgs::Gnss::ConstSharedPtr gnss_;
  std::optional<rclcpp::Time> last_initialize_time_;

  ros2::PublisherPtr<tobas_msgs::msg::RtcmPacket> rtcm_pub_;
  ros2::SubscriberPtr<tobas_msgs::Gnss> gnss_sub_;
  ros2::TimerPtr poll_rtcm_packet_timer_, send_cur_pos_timer_;

  // Join the initialization worker before destroying the timers referenced by its callback.
  NtripClient ntrip_client_;

  bool positionAvailable() const;
  void startCommunication();
  void stopCommunication();
  void pollRtcmPacket();
  void sendCurrentPosition();
  void gnssCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss);
  void onNtripClientInitializationFinished(const std::expected<void, std::string>& _result);
};

NtripClientNode::NtripClientNode(const rclcpp::NodeOptions& _options)
  : super("ntrip_client", nodeOptions_Default(_options))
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

  gnss_sub_ = createSubscriber<tobas_msgs::Gnss>(topic::kGnss, &self::gnssCb, this);

  poll_rtcm_packet_timer_ = createTimer(20ms, &self::pollRtcmPacket, this, false);
  send_cur_pos_timer_ = createTimer(1s, &self::sendCurrentPosition, this, false);
}

bool NtripClientNode::positionAvailable() const
{
  return gnss_ && gnss_->fix_type >= tobas_msgs::msg::Gnss::FIX_2D;
}

void NtripClientNode::startCommunication()
{
  poll_rtcm_packet_timer_->reset();
  send_cur_pos_timer_->reset();
}

void NtripClientNode::stopCommunication()
{
  poll_rtcm_packet_timer_->cancel();
  send_cur_pos_timer_->cancel();
}

void NtripClientNode::pollRtcmPacket()
{
  if (ntrip_client_.status() != NtripClient::Status::kConnected) {
    return;
  }

  const auto packet = ntrip_client_.receiveRtcmData();
  if (!packet) {
    TOBAS_ERROR(packet.error());
    stopCommunication();
    return;
  }

  if (packet->empty()) {
    return;
  }

  auto msg = std::make_unique<tobas_msgs::msg::RtcmPacket>();
  msg->header.stamp = now();
  msg->data = std::move(*packet);
  rtcm_pub_->publish(std::move(msg));
}

void NtripClientNode::sendCurrentPosition()
{
  if (ntrip_client_.status() != NtripClient::Status::kConnected || !positionAvailable()) {
    return;
  }

  const auto gga = nmea::createGgaSentence(*gnss_);
  if (const auto result = ntrip_client_.sendNmeaGga(gga); !result) {
    TOBAS_ERROR(result.error());
    stopCommunication();
  }
}

void NtripClientNode::gnssCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss)
{
  gnss_ = _gnss;

  // Attempt NTRIP initialization when a GNSS position is available and the client is disconnected and idle.
  if (ntrip_client_.status() == NtripClient::Status::kDisconnected && positionAvailable()) {
    const auto cur_time = now();
    constexpr auto kInitializationInterval = 5s;
    if (last_initialize_time_ && cur_time - *last_initialize_time_ < kInitializationInterval) {
      return;
    }

    TOBAS_INFO("Connecting to the NTRIP caster...");
    constexpr auto kInitializationTimeout = 5s;
    ntrip_client_.initialize(
      server_ip_,
      server_port_,
      mount_point_,
      user_name_,
      password_,
      gnss_->latitude,
      gnss_->longitude,
      kInitializationTimeout,
      std::bind(&self::onNtripClientInitializationFinished, this, std::placeholders::_1));

    last_initialize_time_ = cur_time;
  }
}

void NtripClientNode::onNtripClientInitializationFinished(const std::expected<void, std::string>& _result)
{
  if (_result) {
    TOBAS_INFO("Successfully connected to the NTRIP caster.");
    startCommunication();
  }
  else {
    TOBAS_ERROR(_result.error());
  }
}
}  // namespace tobas::ntrip

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::ntrip::NtripClientNode)
