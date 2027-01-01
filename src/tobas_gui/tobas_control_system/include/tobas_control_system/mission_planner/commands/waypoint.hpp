// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <tobas_mission_items/mission_items.hpp>

#include "../fields/acceptance_radius.hpp"
#include "../fields/altitude.hpp"
#include "../fields/altitude_frame.hpp"
#include "../fields/altitude_tolerance.hpp"
#include "../fields/latitude.hpp"
#include "../fields/longitude.hpp"
#include "../fields/max_heading_accel.hpp"
#include "../fields/max_heading_rate.hpp"
#include "../fields/max_horizontal_accel.hpp"
#include "../fields/max_horizontal_jerk.hpp"
#include "../fields/max_horizontal_velocity.hpp"
#include "../fields/max_vertical_accel.hpp"
#include "../fields/max_vertical_jerk.hpp"
#include "../fields/max_vertical_velocity.hpp"
#include "../fields/stop_at_waypoint.hpp"
#include "../fields/timeout.hpp"
#include "./base.hpp"

namespace tobas::gui::ctrl
{
class WaypointWidget : public BaseCommandWidget
{
  Q_OBJECT

public:
  explicit WaypointWidget();

  const char* name() const override;

  mission::Waypoint dump() const;
  void load(const mission::Waypoint& _src);

  double latitude() const;
  double longitude() const;
  double altitude() const;
  mission::AltitudeFrame altitudeFrame() const;
  bool stopAtWaypoint() const;
  double maxHorizontalVelocity() const;
  double maxHorizontalAccel() const;
  double maxHorizontalJerk() const;
  double maxVerticalVelocity() const;
  double maxVerticalAccel() const;
  double maxVerticalJerk() const;
  double maxHeadingRate() const;
  double maxHeadingAccel() const;
  double acceptanceRadius() const;
  double altitudeTolerance() const;
  double timeout() const;

  void latitude(double _value);
  void longitude(double _value);
  void altitude(double _value);
  void altitudeFrame(mission::AltitudeFrame _value);
  void stopAtWaypoint(bool _value);
  void maxHorizontalVelocity(double _value);
  void maxHorizontalAccel(double _value);
  void maxHorizontalJerk(double _value);
  void maxVerticalVelocity(double _value);
  void maxVerticalAccel(double _value);
  void maxVerticalJerk(double _value);
  void maxHeadingRate(double _value);
  void maxHeadingAccel(double _value);
  void acceptanceRadius(double _value);
  void altitudeTolerance(double _value);
  void timeout(double _value);

  bool isSplineSegmentEnd() const;
  void setSplineSegmentEnd(bool _value);

private:
  field::LatitudeWidget* latitude_;
  field::LongitudeWidget* longitude_;
  field::AltitudeWidget* altitude_;
  field::AltitudeFrameWidget* altitude_frame_;
  field::StopAtWaypointWidget* stop_at_waypoint_;
  field::MaxHorizontalVelocityWidget* max_hor_vel_;
  field::MaxHorizontalAccelWidget* max_hor_acc_;
  field::MaxHorizontalJerkWidget* max_hor_jerk_;
  field::MaxVerticalVelocityWidget* max_ver_vel_;
  field::MaxVerticalAccelWidget* max_ver_acc_;
  field::MaxVerticalJerkWidget* max_ver_jerk_;
  field::MaxHeadingRateWidget* max_head_rate_;
  field::MaxHeadingAccelWidget* max_head_acc_;
  field::AcceptanceRadiusWidget* acceptance_radius_;
  field::AltitudeToleranceWidget* altitude_tolerance_;
  field::TimeoutWidget* timeout_;

  bool spline_segment_end_ = true;

  void updateToleranceFieldsEnabled();
};
}  // namespace tobas::gui::ctrl
