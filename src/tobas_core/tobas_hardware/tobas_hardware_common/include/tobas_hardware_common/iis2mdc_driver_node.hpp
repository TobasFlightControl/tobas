// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <string>

#include <tobas_ic_drivers/stmicro/iis2mdc.hpp>
#include <tobas_kdl/rotation.hpp>
#include <tobas_kdl/vector.hpp>
#include <tobas_node/node.hpp>

#include <tobas_msgs_adapter/magnetic_field.hpp>

namespace tobas::hardware
{
/** Publish IIS2MDC measurements with the supplied sensor-to-body rotation. */
class IIS2MDCDriverNode : public BaseNode
{
  using self = IIS2MDCDriverNode;
  using super = BaseNode;

public:
  /** `_sensor_to_body` rotates readings into the body frame after the common sensor Y-axis sign correction. */
  explicit IIS2MDCDriverNode(
    const std::string& _name,
    const std::string& _i2c_device,
    const kdl::Rotation& _sensor_to_body,
    const rclcpp::NodeOptions& _options);

private:
  bool initialize();

  void initializeTimerCb();
  void mainTimerCb();

  const std::string i2c_device_;
  const kdl::Rotation sensor_to_body_;

  stm::IIS2MDC mag_;
  kdl::Vector data_;

  ros2::PublisherPtr<tobas_msgs::MagneticField> mag_pub_;
  ros2::TimerPtr initialize_timer_, main_timer_;
};
}  // namespace tobas::hardware
