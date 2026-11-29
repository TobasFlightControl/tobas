// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <expected>
#include <string>

#include <tobas_drone_core/propulsion_system/electric_propulsion_system/electric_propulsion_system.hpp>
#include <tobas_mcu_driver/tobas_t2/dshot.hpp>
#include <tobas_node/node.hpp>
#include <tobas_tools/control_latency_publisher.hpp>

#include <tobas_drone_msgs_adapter/drone.hpp>
#include <tobas_msgs/msg/rotor_speed_array.hpp>
#include <tobas_msgs/msg/rotor_state_array.hpp>
#include <tobas_msgs/srv/set_rpm_control_gains.hpp>

namespace tobas::hardware
{
/** Control Tobas T2 DShot outputs and publish ESC telemetry. */
class T2DShotDriverNode : public BaseNode
{
  using self = T2DShotDriverNode;
  using super = BaseNode;

  using SetGains = tobas_msgs::srv::SetRpmControlGains;

public:
  explicit T2DShotDriverNode(
    const std::string& _name,
    const std::string& _spi_device,
    const rclcpp::NodeOptions& _options);

private:
  void initialize();
  bool configure();

  void sleep();
  std::expected<void, std::string> transfer();
  std::expected<void, std::string> transferAndSleep();

  void publishCurrentRotorStates();
  void publishErrorRotorStates();

  void droneCb(const Drone::ConstSharedPtr& _drone);
  void targetSpeedsCb(const tobas_msgs::msg::RotorSpeedArray::ConstSharedPtr& _tar_speeds);

  void setGainsCb(const SetGains::Request::ConstSharedPtr& _req, const SetGains::Response::SharedPtr& _res);

  void autoStopTimerCb();

  const std::string spi_device_;
  t2::DShot dshot_;

  bool is_commanded_ = false;
  ElectricPropulsionSystemConfig::ConstSharedPtr eprop_;

  ros2::PublisherPtr<tobas_msgs::msg::RotorStateArray> rotor_states_pub_;
  ControlLatencyPublisher latency_pub_;

  ros2::SubscriberPtr<Drone> drone_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::RotorSpeedArray> tar_speeds_sub_;

  ros2::ServiceServerPtr<SetGains> set_gains_ss_;

  ros2::TimerPtr initialize_timer_, auto_stop_timer_;
};
}  // namespace tobas::hardware
