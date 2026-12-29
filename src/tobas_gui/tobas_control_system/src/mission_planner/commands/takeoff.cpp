// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_control_system/mission_planner/commands/takeoff.hpp"

namespace tobas::gui::ctrl
{
TakeoffWidget::TakeoffWidget()
{
  altitude_ = new field::AltitudeWidget();
  altitude_frame_ = new field::AltitudeFrameWidget();
  max_speed_ = new field::TakeoffMaxSpeedWidget();
  max_accel_ = new field::TakeoffMaxAccelWidget();
  max_jerk_ = new field::TakeoffMaxJerkWidget();
  altitude_tolerance_ = new field::AltitudeToleranceWidget();
  timeout_ = new field::TimeoutWidget(10.0, "Extra time to reach the target altitude. On timeout, land if airborne.");

  addField(altitude_);
  addField(altitude_frame_);
  addField(max_speed_, true);
  addField(max_accel_, true);
  addField(max_jerk_, true);
  addField(altitude_tolerance_);
  addField(timeout_);
}

const char* TakeoffWidget::name() const
{
  return "Takeoff";
}

mission::Takeoff TakeoffWidget::dump() const
{
  mission::Takeoff res;

  res.altitude = altitude();
  res.altitude_frame = altitudeFrame();
  res.max_speed = maxSpeed();
  res.max_accel = maxAccel();
  res.max_jerk = maxJerk();
  res.altitude_tolerance = altitudeTolerance();
  res.timeout = timeout();

  return res;
}

void TakeoffWidget::load(const mission::Takeoff& _src)
{
  altitude(_src.altitude);
  altitudeFrame(_src.altitude_frame);
  maxSpeed(_src.max_speed);
  maxAccel(_src.max_accel);
  maxJerk(_src.max_jerk);
  altitudeTolerance(_src.altitude_tolerance);
  timeout(_src.timeout);
}

double TakeoffWidget::altitude() const
{
  return altitude_->getValue();
}

mission::AltitudeFrame TakeoffWidget::altitudeFrame() const
{
  return altitude_frame_->getValue();
}

double TakeoffWidget::maxSpeed() const
{
  return getValueOrDefault(max_speed_);
}

double TakeoffWidget::maxAccel() const
{
  return getValueOrDefault(max_accel_);
}

double TakeoffWidget::maxJerk() const
{
  return getValueOrDefault(max_jerk_);
}

double TakeoffWidget::altitudeTolerance() const
{
  return getValueOrDefault(altitude_tolerance_);
}

double TakeoffWidget::timeout() const
{
  return getValueOrDefault(timeout_);
}

void TakeoffWidget::altitude(double _value)
{
  altitude_->setValue(_value);
}

void TakeoffWidget::altitudeFrame(mission::AltitudeFrame _value)
{
  altitude_frame_->setValue(_value);
}

void TakeoffWidget::maxSpeed(double _value)
{
  setValueOrDefault(max_speed_, _value);
}

void TakeoffWidget::maxAccel(double _value)
{
  setValueOrDefault(max_accel_, _value);
}

void TakeoffWidget::maxJerk(double _value)
{
  setValueOrDefault(max_jerk_, _value);
}

void TakeoffWidget::altitudeTolerance(double _value)
{
  setValueOrDefault(altitude_tolerance_, _value);
}

void TakeoffWidget::timeout(double _value)
{
  setValueOrDefault(timeout_, _value);
}
}  // namespace tobas::gui::ctrl
