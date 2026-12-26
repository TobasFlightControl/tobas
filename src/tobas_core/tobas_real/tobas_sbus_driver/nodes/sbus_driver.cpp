// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <functional>

#include <tobas_constants/ros.hpp>
#include <tobas_node/node.hpp>

#include <tobas_msgs/msg/sbus.hpp>

#include "tobas_sbus_driver/sbus.hpp"

using namespace std::chrono_literals;

namespace tobas
{
class SbusDriverNode : public BaseNode
{
  using self = SbusDriverNode;
  using super = BaseNode;

public:
  explicit SbusDriverNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());
  ~SbusDriverNode() override;

private:
  std::string device_;
  SBUS sbus_;

  ros2::PublisherPtr<tobas_msgs::msg::Sbus> sbus_pub_;
  ros2::TimerPtr initialize_timer_;

  void initialize();
  void onPacket(const SBUS::Packet& _packet);
};

SbusDriverNode::SbusDriverNode(const rclcpp::NodeOptions& _options)
  : super("sbus_driver", nodeOptions_Default(_options)), sbus_(std::bind_front(&self::onPacket, this))
{
  device_ = getStringParam("device", "");
  if (device_.empty()) {
    TOBAS_WARN("No device name specified. This node will not work.");
    return;
  }

  sbus_pub_ = createPublisher<tobas_msgs::msg::Sbus>(topic::kSbus);

  initialize_timer_ = createWallTimer(1s, &self::initialize, this);
}

SbusDriverNode::~SbusDriverNode()
{
  // The receive callback uses the publisher, so stop it before member destruction releases the publisher.
  sbus_.stop();
  sbus_.spin();
}

void SbusDriverNode::initialize()
{
  if (!sbus_.initialize(device_.c_str())) {
    TOBAS_WARN("Failed to initialize the S.BUS driver with device '", device_, "'. Retrying...");
    return;
  }

  sbus_.start();

  initialize_timer_->cancel();
}

void SbusDriverNode::onPacket(const SBUS::Packet& _packet)
{
  // Create a message.
  auto sbus_msg = std::make_unique<tobas_msgs::msg::Sbus>();
  sbus_msg->header.stamp = now();

  sbus_msg->periods = _packet.periods;
  sbus_msg->ch17 = _packet.ch17;
  sbus_msg->ch18 = _packet.ch18;
  sbus_msg->frame_lost = _packet.frame_lost;
  sbus_msg->failsafe = _packet.failsafe;

  // Publish the message.
  sbus_pub_->publish(std::move(sbus_msg));
}
}  // namespace tobas

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::SbusDriverNode)
