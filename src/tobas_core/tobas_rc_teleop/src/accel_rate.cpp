// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_rc_teleop/accel_rate.hpp"

#include <tobas_constants/ros.hpp>
#include <tobas_std_tools/unit_conversions.hpp>

namespace tobas::rc
{
AccelRateController::AccelRateController()
{
}

bool AccelRateController::requireHorizontalPosition() const
{
  return false;
}

bool AccelRateController::requireVerticalPosition() const
{
  return false;
}

bool AccelRateController::requireAttitude() const
{
  return true;
}

bool AccelRateController::requireHeading() const
{
  return false;
}

void AccelRateController::initialize(BaseNode* _node, FlightMode _mode)
{
  _node->addDynamicDoubleParam(
    addMode("max_horizontal_accel", _mode), &self::maxHorizontalAccelCb, this, 0.5, 10, 1, 20, " m/s^2");
  _node->addDynamicDoubleParam(
    addMode("max_vertical_accel_up", _mode), &self::maxVerticalAccelUpCb, this, 1.0, 10, 1, 40, " m/s^2");
  _node->addDynamicDoubleParam(
    addMode("max_vertical_accel_down", _mode), &self::maxVerticalAccelDownCb, this, 0.5, 20, 1, 20, " m/s^2");
  _node->addDynamicDoubleParam(
    addMode("max_attitude_rate", _mode), &self::maxAttitudeRateCb, this, 45.0, 8, 1, 16, " dps");
  _node->addDynamicDoubleParam(
    addMode("max_heading_rate", _mode), &self::maxHeadingRateCb, this, 45.0, 8, 1, 16, " dps");
  _node->addDynamicDoubleParam(
    addMode("horizontal_accel_expo", _mode), &self::horizontalAccelExpoCb, this, 5.0, -6, -20, 20);
  _node->addDynamicDoubleParam(addMode("vertical_accel_expo", _mode), &self::verticalAccelExpoCb, this, 5.0, 0, -20, 20);
  _node->addDynamicDoubleParam(addMode("attitude_expo", _mode), &self::attitudeExpoCb, this, 5.0, 0, -20, 20);
  _node->addDynamicDoubleParam(addMode("heading_expo", _mode), &self::headingExpoCb, this, 5.0, -3, -20, 20);

  accel_pub_ = _node->createPublisher<tobas_command_msgs::Accel>(topic::kAccelCmd);
  rate_pub_ = _node->createPublisher<tobas_command_msgs::Rate>(topic::kRateCmd);
}

void AccelRateController::reset(const builtin_interfaces::msg::Time&, const tobas_msgs::Odometry&, bool)
{
}

void AccelRateController::update(const tobas_msgs::RCInput& _rcin, const tobas_msgs::Odometry& _setpoint, bool)
{
  // Horizontal acceleration & Attitude rate
  if (_rcin.sub_mode)  // Translation mode
  {
    tar_acc_G_.x(expoRemap(_rcin.pitch, hor_acc_expo_, -max_hor_acc_, max_hor_acc_));
    tar_acc_G_.y(-expoRemap(_rcin.roll, hor_acc_expo_, -max_hor_acc_, max_hor_acc_));
    tar_gyro_B_.x(0.0);
    tar_gyro_B_.y(0.0);
  }
  else  // Rotation mode
  {
    tar_gyro_B_.x(expoRemap(_rcin.roll, atti_expo_, -max_atti_rate_, max_atti_rate_));
    tar_gyro_B_.y(expoRemap(_rcin.pitch, atti_expo_, -max_atti_rate_, max_atti_rate_));
    tar_acc_G_.x(0.0);
    tar_acc_G_.y(0.0);
  }

  // Vertical acceleration
  tar_acc_G_.z(expoRemap(_rcin.throttle, ver_acc_expo_, -max_ver_acc_down_, max_ver_acc_up_));

  // Heading rate
  tar_gyro_B_.z(expoRemap(_rcin.yaw, head_expo_, -max_head_rate_, max_head_rate_));

  // Compute the acceleration wrt. the world frame.
  const auto cur_yaw = _setpoint.frame.M.getYaw();
  const auto tar_acc_W = kdl::Rotation::RotZ(cur_yaw) * tar_acc_G_;

  // Publish commands.
  publishAccel(_rcin.header.stamp, tar_acc_W);
  publishRate(_rcin.header.stamp, tar_gyro_B_);
}

void AccelRateController::publishAccel(const builtin_interfaces::msg::Time& _stamp, const kdl::Vector& _acc)
{
  auto cmd = std::make_unique<tobas_command_msgs::Accel>();
  cmd->header.stamp = _stamp;
  cmd->priority.data = tobas_command_msgs::msg::Priority::MANUAL;
  cmd->accel = _acc;

  accel_pub_->publish(std::move(cmd));
}

void AccelRateController::publishRate(const builtin_interfaces::msg::Time& _stamp, const kdl::Vector& _rate)
{
  auto cmd = std::make_unique<tobas_command_msgs::Rate>();
  cmd->header.stamp = _stamp;
  cmd->priority.data = tobas_command_msgs::msg::Priority::MANUAL;
  cmd->rate = _rate;

  rate_pub_->publish(std::move(cmd));
}

void AccelRateController::maxHorizontalAccelCb(double _p)
{
  max_hor_acc_ = _p;
}

void AccelRateController::maxVerticalAccelUpCb(double _p)
{
  max_ver_acc_up_ = _p;
}

void AccelRateController::maxVerticalAccelDownCb(double _p)
{
  max_ver_acc_down_ = _p;
}

void AccelRateController::maxAttitudeRateCb(double _p)
{
  max_atti_rate_ = st::deg2rad(_p);
}

void AccelRateController::maxHeadingRateCb(double _p)
{
  max_head_rate_ = st::deg2rad(_p);
}

void AccelRateController::horizontalAccelExpoCb(double _p)
{
  hor_acc_expo_ = _p / kExpoScale;
}

void AccelRateController::verticalAccelExpoCb(double _p)
{
  ver_acc_expo_ = _p / kExpoScale;
}

void AccelRateController::attitudeExpoCb(double _p)
{
  atti_expo_ = _p / kExpoScale;
}

void AccelRateController::headingExpoCb(double _p)
{
  head_expo_ = _p / kExpoScale;
}
}  // namespace tobas::rc
